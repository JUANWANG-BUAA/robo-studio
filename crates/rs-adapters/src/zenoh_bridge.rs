//! Pure-std Zenoh REST / `rmw_zenoh` Bridge Adapter (`ZenohRos2Adapter`).
//!
//! Connects to any `zenohd` REST plugin / `rmw_zenoh` HTTP endpoint:
//! - Probes `GET /@/*/router` for router identity and status
//! - Discovers ROS 2 / Zenoh key expressions via `GET /rt/**`
//! - Publishes outbound `/cmd_vel` and `/goal_pose` via HTTP `PUT`
//! - Gracefully handles offline/unreachable routers without panicking or error-spamming.

use std::time::{Duration, Instant};

use serde_json::{json, Value};

use rs_core::wire::{
    default_entities, NavGoal, StudioMetrics, TelemetryTimelinePayload, TimelineMark,
};

use crate::simplecar_http::proxy_request;
use crate::traits::{AdapterEvent, DataSourceAdapter, DataSourceManifest, TimelineCommand};

const PROBE_INTERVAL_SECS: f64 = 2.0;

pub struct ZenohRos2Adapter {
    endpoint_url: String,
    connected: bool,
    router_info: Option<Value>,
    discovered_keys: Vec<String>,
    last_probe_error: Option<String>,
    last_probe_at: Option<Instant>,
    probe_count: u64,
    cursor_ns: u64,
    outbound_commands: u64,
    last_nav_goal: Option<NavGoal>,
    playing: bool,
}

impl ZenohRos2Adapter {
    pub fn manifest(active_source_id: &str, default_url: &str) -> DataSourceManifest {
        let status = if active_source_id == "zenoh_ros2_dds" || active_source_id == "zenoh_bridge" {
            "active"
        } else {
            "available"
        };
        DataSourceManifest {
            id: "zenoh_ros2_dds".to_string(),
            name: "Zenoh / rmw_zenoh ROS 2 Bridge".to_string(),
            protocol: "zenoh-rest-v1".to_string(),
            description: "Pure-std Zenoh REST / rmw_zenoh bridge discovering /rt/** topics, /@/*/router status, and publishing PUT /cmd_vel & /goal_pose.".to_string(),
            capabilities: vec![
                "pointcloud2".to_string(),
                "tf2".to_string(),
                "nav_odometry".to_string(),
                "zenoh_rest".to_string(),
                "cmd_vel".to_string(),
                "goal_pose".to_string(),
            ],
            status: status.to_string(),
            default_url: Some(default_url.to_string()),
        }
    }

    pub fn new(endpoint: &str) -> Self {
        let endpoint_url = normalize_zenoh_endpoint(endpoint);
        Self {
            endpoint_url,
            connected: false,
            router_info: None,
            discovered_keys: Vec::new(),
            last_probe_error: None,
            last_probe_at: None,
            probe_count: 0,
            cursor_ns: 0,
            outbound_commands: 0,
            last_nav_goal: None,
            playing: true,
        }
    }

    pub fn endpoint_url(&self) -> &str {
        &self.endpoint_url
    }

    pub fn is_connected(&self) -> bool {
        self.connected
    }

    pub fn discovered_keys(&self) -> &[String] {
        &self.discovered_keys
    }

    /// Performs a single bounded HTTP probe against `GET /@/*/router` and `GET /rt/**`.
    pub fn probe_once(&mut self) {
        self.probe_count += 1;
        self.last_probe_at = Some(Instant::now());
        let timeout = Duration::from_millis(180);

        match proxy_request(&self.endpoint_url, "GET", "/@/*/router", None, timeout) {
            Ok(resp) if resp.status_code < 400 => {
                self.connected = true;
                self.last_probe_error = None;
                self.router_info = serde_json::from_slice::<Value>(&resp.body).ok();

                // Query discovered ROS 2 topics under /rt/**
                if let Ok(rt_resp) =
                    proxy_request(&self.endpoint_url, "GET", "/rt/**", None, timeout)
                {
                    if rt_resp.status_code < 400 {
                        if let Ok(val) = serde_json::from_slice::<Value>(&rt_resp.body) {
                            self.discovered_keys = extract_zenoh_keys(&val);
                        }
                    }
                }
            }
            Ok(resp) => {
                self.connected = false;
                self.last_probe_error = Some(format!(
                    "zenohd REST responded HTTP {} on /@/*/router",
                    resp.status_code
                ));
            }
            Err(e) => {
                self.connected = false;
                self.last_probe_error = Some(format!(
                    "zenohd REST offline at {} ({e}); start `zenohd --rest-http-port 8000` or `rmw_zenohd`",
                    self.endpoint_url
                ));
            }
        }
    }

    /// Publishes an outbound `/cmd_vel` Twist JSON command via HTTP `PUT /rt/cmd_vel`.
    pub fn publish_cmd_vel(&mut self, vx: f64, vy: f64, wz: f64) -> Result<u16, String> {
        let body = serde_json::to_vec(&json!({
            "linear": { "x": vx, "y": vy, "z": 0.0 },
            "angular": { "x": 0.0, "y": 0.0, "z": wz },
        }))
        .map_err(|e| format!("serialize cmd_vel: {e}"))?;
        let resp = proxy_request(
            &self.endpoint_url,
            "PUT",
            "/rt/cmd_vel",
            Some(&body),
            Duration::from_millis(400),
        )?;
        self.outbound_commands += 1;
        Ok(resp.status_code)
    }

    /// Publishes an outbound `/goal_pose` PoseStamped JSON command via HTTP `PUT /rt/goal_pose`.
    pub fn publish_goal_pose(&mut self, goal: NavGoal) -> Result<u16, String> {
        self.last_nav_goal = Some(goal);
        let half = (goal.yaw as f64) * 0.5;
        let body = serde_json::to_vec(&json!({
            "header": { "frame_id": "map" },
            "pose": {
                "position": { "x": goal.x, "y": goal.y, "z": 0.0 },
                "orientation": { "x": 0.0, "y": 0.0, "z": half.sin(), "w": half.cos() }
            }
        }))
        .map_err(|e| format!("serialize goal_pose: {e}"))?;
        let resp = proxy_request(
            &self.endpoint_url,
            "PUT",
            "/rt/goal_pose",
            Some(&body),
            Duration::from_millis(400),
        )?;
        self.outbound_commands += 1;
        Ok(resp.status_code)
    }
}

fn normalize_zenoh_endpoint(raw: &str) -> String {
    let t = raw.trim();
    if t.is_empty() {
        return "http://127.0.0.1:8000".to_string();
    }
    if t.starts_with("http://") {
        t.trim_end_matches('/').to_string()
    } else if let Some(rest) = t.strip_prefix("tcp/") {
        format!("http://{}", rest.trim_end_matches('/'))
    } else {
        format!("http://{}", t.trim_end_matches('/'))
    }
}

fn extract_zenoh_keys(val: &Value) -> Vec<String> {
    let mut keys = Vec::new();
    if let Some(arr) = val.as_array() {
        for item in arr {
            if let Some(k) = item.get("key").and_then(Value::as_str) {
                if !keys.iter().any(|x| x == k) {
                    keys.push(k.to_string());
                }
            }
        }
    } else if let Some(obj) = val.as_object() {
        if let Some(k) = obj.get("key").and_then(Value::as_str) {
            keys.push(k.to_string());
        } else {
            for k in obj.keys() {
                keys.push(k.clone());
            }
        }
    }
    keys.sort();
    keys
}

impl DataSourceAdapter for ZenohRos2Adapter {
    fn id(&self) -> &str {
        "zenoh_ros2_dds"
    }

    fn mode(&self) -> &str {
        "live"
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        self.cursor_ns = self
            .cursor_ns
            .saturating_add((dt_sec.max(0.0) * 1_000_000_000.0) as u64);

        let should_probe = self
            .last_probe_at
            .map_or(true, |t| t.elapsed().as_secs_f64() >= PROBE_INTERVAL_SECS);
        if should_probe {
            self.probe_once();
            return vec![AdapterEvent::TelemetryAndTimeline {
                timestamp_ns: self.cursor_ns,
                payload: self.telemetry(),
            }];
        }
        Vec::new()
    }

    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        match cmd {
            TimelineCommand::Play => self.playing = true,
            TimelineCommand::Pause => self.playing = false,
            TimelineCommand::Toggle => self.playing = !self.playing,
            TimelineCommand::Reset => {
                self.probe_once();
            }
            _ => {}
        }
        vec![AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        }]
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        let mut marks = Vec::new();
        marks.push(TimelineMark {
            ts_ns: self.cursor_ns,
            label: if self.connected {
                format!(
                    "zenoh_connected ({} keys)",
                    self.discovered_keys.len()
                )
            } else {
                format!("zenoh_standby ({})", self.endpoint_url)
            },
            kind: if self.connected {
                "mark".to_string()
            } else {
                "warn".to_string()
            },
        });
        TelemetryTimelinePayload {
            source_id: "zenoh_ros2_dds".to_string(),
            mode: "live".to_string(),
            playing: self.playing,
            speed: 1.0,
            cursor_ns: self.cursor_ns,
            start_ns: 0,
            end_ns: self.cursor_ns.max(60_000_000_000),
            marks,
            metrics: StudioMetrics::default(),
            entities: default_entities(),
        }
    }

    fn set_nav_goal(&mut self, goal: NavGoal) -> Vec<AdapterEvent> {
        let _ = self.publish_goal_pose(goal);
        vec![AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        }]
    }

    fn last_parse_info(&self) -> Option<Value> {
        Some(json!({
            "protocol": "zenoh-rest-v1",
            "endpoint": self.endpoint_url,
            "connected": self.connected,
            "probe_count": self.probe_count,
            "discovered_keys": self.discovered_keys,
            "router_info": self.router_info,
            "outbound_commands": self.outbound_commands,
            "last_nav_goal": self.last_nav_goal,
            "status_note": self.last_probe_error,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn zenoh_bridge_handles_offline_gracefully_and_talks_to_mock_rest_router() {
        // 1. Offline probe never panics and reports helpful standby status
        let mut offline = ZenohRos2Adapter::new("http://127.0.0.1:1");
        let events = offline.tick(0.05);
        assert!(!events.is_empty());
        assert!(!offline.is_connected());
        let info = offline.last_parse_info().unwrap();
        assert_eq!(info["connected"], false);

        // 2. Mock zenohd REST server handling GET /@/*/router, GET /rt/**, PUT /rt/goal_pose
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let handle = thread::spawn(move || {
            for _ in 0..3 {
                if let Ok((mut s, _)) = listener.accept() {
                    let _ = s.set_read_timeout(Some(Duration::from_millis(200)));
                    let mut req_buf = Vec::new();
                    let mut tmp = [0u8; 2048];
                    loop {
                        match s.read(&mut tmp) {
                            Ok(0) => break,
                            Ok(n) => {
                                req_buf.extend_from_slice(&tmp[..n]);
                                if let Some(pos) = req_buf.windows(4).position(|w| w == b"\r\n\r\n")
                                {
                                    let hdr = String::from_utf8_lossy(&req_buf[..pos]);
                                    let clen = hdr
                                        .lines()
                                        .find_map(|l| {
                                            let (k, v) = l.split_once(':')?;
                                            if k.trim().eq_ignore_ascii_case("content-length") {
                                                v.trim().parse::<usize>().ok()
                                            } else {
                                                None
                                            }
                                        })
                                        .unwrap_or(0);
                                    if req_buf.len() >= pos + 4 + clen {
                                        break;
                                    }
                                }
                            }
                            Err(_) => break,
                        }
                    }
                    let req = String::from_utf8_lossy(&req_buf);
                    let body = if req.starts_with("GET /@/*/router") {
                        r#"[{"key":"@/abc/router","value":{"zid":"abc","version":"1.0"}}]"#
                    } else if req.starts_with("GET /rt/**") {
                        r#"[{"key":"rt/livox/lidar","value":""},{"key":"rt/tf","value":""},{"key":"rt/joint_states","value":""}]"#
                    } else {
                        r#"{"ok":true}"#
                    };
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        body.len(),
                        body
                    );
                    let _ = s.write_all(resp.as_bytes());
                    let _ = s.flush();
                }
            }
        });

        let mut bridge = ZenohRos2Adapter::new(&format!("http://{addr}"));
        bridge.probe_once();
        assert!(bridge.is_connected());
        assert_eq!(
            bridge.discovered_keys(),
            &["rt/joint_states", "rt/livox/lidar", "rt/tf"]
        );
        let code = bridge
            .publish_goal_pose(NavGoal {
                x: 2.5,
                y: -1.0,
                yaw: 0.5,
            })
            .expect("PUT goal_pose");
        assert_eq!(code, 200);
        let _ = handle.join();
    }
}
