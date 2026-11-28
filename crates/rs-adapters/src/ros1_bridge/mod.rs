//! Native Pure-Std ROS 1 Master XML-RPC + Live TCPROS Topic Streaming Client (`ros1_bridge`).
//!
//! Zero external `rospy`/`roscpp`/HTTP/XML dependencies — uses `std::net::TcpStream` directly:
//! - Discovers ROS 1 nodes and topics via Master XML-RPC (`getSystemState`, `getTopicTypes`).
//! - Negotiates live topic subscriptions via `lookupNode` + publisher `requestTopic("TCPROS")`,
//!   executes the TCPROS connection header handshake, and streams length-prefixed binary frames
//!   into `rs_core::rosbag1` decoders (`LaserScan`, `Odometry`, or dynamic `.msg` reflection).
//! - Exposes thread-safe [`Ros1BridgeService`] with `drain_live_events()`, `latest_points()`,
//!   and `latest_scalars()` so `rs-server` can ingest live ROS 1 telemetry seamlessly.

mod tcpros;
mod xmlrpc;

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use serde::{Deserialize, Serialize};

pub use tcpros::{decode_tcpros_header, encode_tcpros_header, read_tcpros_header};

pub const DEFAULT_ROS1_MASTER_URI: &str = "http://127.0.0.1:11311";
pub(super) const XMLRPC_TIMEOUT: Duration = Duration::from_millis(600);

#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1TopicInfo {
    pub topic: String,
    pub msg_type: String,
    #[serde(default)]
    pub publishers: Vec<String>,
    #[serde(default)]
    pub subscribers: Vec<String>,
    #[serde(default)]
    pub msg_count: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1Status {
    pub master_uri: String,
    pub connected: bool,
    pub mode: String,
    pub nodes: Vec<String>,
    pub topics: Vec<Ros1TopicInfo>,
    pub bags_loaded: usize,
    pub last_error: Option<String>,
    pub demo_mode: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1SubscribeResult {
    pub topic: String,
    pub msg_type: String,
    pub md5sum: String,
    pub publisher_uri: String,
    pub tcpros_host: String,
    pub tcpros_port: u16,
    pub active: bool,
}

#[derive(Debug, Default)]
pub(super) struct LiveEventsBuffer {
    pub pending_points: Vec<[f32; 4]>,
    pub pending_scalars: Vec<(String, f64)>,
    pub latest_points: Vec<[f32; 4]>,
    pub latest_scalars: BTreeMap<String, f64>,
}

struct ActiveSubscription {
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl ActiveSubscription {
    fn stop_and_join(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

#[derive(Default)]
struct SubscriptionRegistry {
    subs: Mutex<BTreeMap<String, ActiveSubscription>>,
}

impl Drop for SubscriptionRegistry {
    fn drop(&mut self) {
        if let Ok(mut map) = self.subs.lock() {
            for (_, sub) in map.iter_mut() {
                sub.stop_and_join();
            }
        }
    }
}

#[derive(Clone)]
pub struct Ros1BridgeService {
    inner: Arc<Mutex<Ros1Status>>,
    live: Arc<Mutex<LiveEventsBuffer>>,
    registry: Arc<SubscriptionRegistry>,
}

impl std::fmt::Debug for Ros1BridgeService {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Ros1BridgeService")
            .field("status", &self.status())
            .finish()
    }
}

impl Default for Ros1BridgeService {
    fn default() -> Self {
        Self::new(DEFAULT_ROS1_MASTER_URI)
    }
}

impl Ros1BridgeService {
    pub fn new(master_uri: impl Into<String>) -> Self {
        Self {
            inner: Arc::new(Mutex::new(Ros1Status {
                master_uri: master_uri.into(),
                connected: false,
                mode: "xmlrpc_tcpros".to_string(),
                nodes: Vec::new(),
                topics: Vec::new(),
                bags_loaded: 0,
                last_error: None,
                demo_mode: false,
            })),
            live: Arc::new(Mutex::new(LiveEventsBuffer::default())),
            registry: Arc::new(SubscriptionRegistry::default()),
        }
    }

    pub fn status(&self) -> Ros1Status {
        self.inner.lock().unwrap().clone()
    }

    pub fn connect(&self, master_uri: &str) -> Ros1Status {
        let clean_uri = master_uri.trim().to_string();
        let res = xmlrpc::query_ros1_master(&clean_uri);
        let mut guard = self.inner.lock().unwrap();
        guard.master_uri = clean_uri;
        guard.mode = "xmlrpc_tcpros".to_string();
        match res {
            Ok((nodes, topics)) => {
                // Preserve existing msg_count across reconnects if topic names match
                let prev_counts: BTreeMap<String, u64> = guard
                    .topics
                    .iter()
                    .map(|t| (t.topic.clone(), t.msg_count))
                    .collect();
                guard.connected = true;
                guard.nodes = nodes;
                guard.topics = topics
                    .into_iter()
                    .map(|mut t| {
                        if let Some(&c) = prev_counts.get(&t.topic) {
                            t.msg_count = c;
                        }
                        t
                    })
                    .collect();
                guard.last_error = None;
                guard.demo_mode = false;
            }
            Err(err) => {
                guard.connected = false;
                guard.last_error = Some(err);
            }
        }
        guard.clone()
    }

    pub fn record_bag_loaded(&self, topics: Vec<Ros1TopicInfo>, demo_mode: bool) {
        let mut guard = self.inner.lock().unwrap();
        guard.bags_loaded = guard.bags_loaded.saturating_add(1);
        guard.demo_mode = demo_mode;
        if !guard.connected {
            guard.topics = topics;
            if demo_mode && guard.nodes.is_empty() {
                guard.nodes = vec!["/robostudio_ros1_noetic_sim".to_string()];
            }
        }
    }

    /// Subscribes live to a ROS 1 topic over XML-RPC (`getSystemState` -> `lookupNode` ->
    /// `requestTopic("TCPROS")`) + TCPROS connection handshake, spawning a bounded background
    /// reader thread (at most 1 active subscription per topic).
    pub fn subscribe_topic(
        &self,
        topic: &str,
        msg_type: &str,
    ) -> Result<Ros1SubscribeResult, String> {
        let topic_clean = topic.trim();
        if topic_clean.is_empty() {
            return Err("ROS 1 topic name must not be empty".to_string());
        }

        let (master_uri, known_publishers, known_type) = {
            let st = self.inner.lock().unwrap();
            let existing = st.topics.iter().find(|t| t.topic == topic_clean);
            let pubs = existing.map(|t| t.publishers.clone()).unwrap_or_default();
            let ty = existing.map(|t| t.msg_type.clone()).unwrap_or_default();
            (st.master_uri.clone(), pubs, ty)
        };

        // 1. Discover publisher node name (refresh via getSystemState if not yet cached)
        let mut publishers = known_publishers;
        let mut resolved_req_type = if !msg_type.trim().is_empty() {
            msg_type.trim().to_string()
        } else {
            known_type
        };

        if publishers.is_empty() {
            if let Ok((nodes, topics)) = xmlrpc::query_ros1_master(&master_uri) {
                if let Some(tinfo) = topics.iter().find(|t| t.topic == topic_clean) {
                    publishers = tinfo.publishers.clone();
                    if resolved_req_type.is_empty() && tinfo.msg_type != "unknown" {
                        resolved_req_type = tinfo.msg_type.clone();
                    }
                }
                let mut st = self.inner.lock().unwrap();
                st.connected = true;
                st.nodes = nodes;
                for incoming in topics {
                    if !st.topics.iter().any(|t| t.topic == incoming.topic) {
                        st.topics.push(incoming);
                    }
                }
            }
        }

        // 2. Resolve publisher XML-RPC URI via Master `lookupNode` (or direct fallback)
        let publisher_uri = if let Some(pub_node) = publishers.first() {
            if pub_node.starts_with("http://") || pub_node.starts_with("HTTP://") {
                pub_node.clone()
            } else {
                xmlrpc::xmlrpc_lookup_node(&master_uri, pub_node)
                    .unwrap_or_else(|_| master_uri.clone())
            }
        } else {
            master_uri.clone()
        };

        // 3. Negotiate TCPROS endpoint via publisher Slave `requestTopic`
        let (tcpros_host, tcpros_port) = xmlrpc::xmlrpc_request_topic(&publisher_uri, topic_clean)?;

        // 4. Open TCP connection & execute TCPROS connection header handshake
        let hs = tcpros::connect_and_handshake_tcpros(
            &tcpros_host,
            tcpros_port,
            topic_clean,
            &resolved_req_type,
        )?;

        // 5. Enforce max 1 active subscription per topic: stop any prior reader first
        {
            let mut map = self.registry.subs.lock().unwrap();
            if let Some(mut old) = map.remove(topic_clean) {
                drop(map);
                old.stop_and_join();
            }
        }

        let stop = Arc::new(AtomicBool::new(false));
        let handle = tcpros::spawn_tcpros_reader(
            hs.stream,
            topic_clean.to_string(),
            hs.resolved_type.clone(),
            hs.message_definition,
            Arc::clone(&stop),
            Arc::clone(&self.inner),
            Arc::clone(&self.live),
        );

        {
            let mut map = self.registry.subs.lock().unwrap();
            map.insert(
                topic_clean.to_string(),
                ActiveSubscription {
                    stop,
                    handle: Some(handle),
                },
            );
        }

        // Ensure topic is visible in Ros1Status with "/robostudio" listed as subscriber
        {
            let mut st = self.inner.lock().unwrap();
            if let Some(info) = st.topics.iter_mut().find(|t| t.topic == topic_clean) {
                if !info.subscribers.iter().any(|s| s == "/robostudio") {
                    info.subscribers.push("/robostudio".to_string());
                }
                if info.msg_type == "unknown" || info.msg_type.is_empty() {
                    info.msg_type = hs.resolved_type.clone();
                }
            } else {
                st.topics.push(Ros1TopicInfo {
                    topic: topic_clean.to_string(),
                    msg_type: hs.resolved_type.clone(),
                    publishers,
                    subscribers: vec!["/robostudio".to_string()],
                    msg_count: 0,
                });
            }
        }

        Ok(Ros1SubscribeResult {
            topic: topic_clean.to_string(),
            msg_type: hs.resolved_type,
            md5sum: hs.md5sum,
            publisher_uri,
            tcpros_host,
            tcpros_port,
            active: true,
        })
    }

    pub fn unsubscribe_topic(&self, topic: &str) -> bool {
        let removed = {
            let mut map = self.registry.subs.lock().unwrap();
            map.remove(topic.trim())
        };
        if let Some(mut sub) = removed {
            sub.stop_and_join();
            true
        } else {
            false
        }
    }

    /// Drains newly received live TCPROS 3D points and `(signal_name, value)` scalar series.
    pub fn drain_live_events(&self) -> (Vec<[f32; 4]>, Vec<(String, f64)>) {
        let mut buf = self.live.lock().unwrap();
        let pts = std::mem::take(&mut buf.pending_points);
        let scalars = std::mem::take(&mut buf.pending_scalars);
        (pts, scalars)
    }

    /// Returns a snapshot of the latest decoded scalar values across all live ROS 1 topics.
    pub fn latest_scalars(&self) -> BTreeMap<String, f64> {
        self.live.lock().unwrap().latest_scalars.clone()
    }

    /// Returns a snapshot of the latest decoded 3D scan points from live ROS 1 topics.
    pub fn latest_points(&self) -> Vec<[f32; 4]> {
        self.live.lock().unwrap().latest_points.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rs_core::rosbag1::{Ros1Writer, DEMO_WHEEL_DIAG_DEF, DEMO_WHEEL_DIAG_TYPE};
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;
    use std::time::Instant;

    #[test]
    fn tcpros_header_roundtrip_and_validation() {
        let encoded = encode_tcpros_header(&[
            ("callerid", "/robostudio_sub"),
            ("topic", "/scan"),
            ("type", "sensor_msgs/LaserScan"),
            ("md5sum", "90c7ef2dc6895d81024acba2ac42f369"),
            ("tcp_nodelay", "1"),
        ]);
        let decoded = decode_tcpros_header(&encoded).expect("decode tcpros");
        assert_eq!(decoded["callerid"], "/robostudio_sub");
        assert_eq!(decoded["topic"], "/scan");
        assert_eq!(decoded["type"], "sensor_msgs/LaserScan");
        assert_eq!(decoded["md5sum"], "90c7ef2dc6895d81024acba2ac42f369");
        assert_eq!(decoded["tcp_nodelay"], "1");

        let mut cursor = std::io::Cursor::new(&encoded);
        let decoded_stream = read_tcpros_header(&mut cursor).expect("stream tcpros");
        assert_eq!(decoded_stream, decoded);

        assert!(decode_tcpros_header(&[0x01, 0x02]).is_err());
        assert!(decode_tcpros_header(&[0xFF, 0x00, 0x00, 0x00, 0x01]).is_err());
    }

    #[test]
    fn discovers_nodes_and_topics_against_mock_xmlrpc_master() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock xmlrpc");
        let addr = listener.local_addr().unwrap();

        let server_jh = thread::spawn(move || {
            for _ in 0..2 {
                let (mut stream, _) = listener.accept().expect("accept");
                let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
                let mut buf = [0u8; 4096];
                let n = stream.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);

                let xml = if req.contains("<methodName>getSystemState</methodName>") {
                    r#"<?xml version="1.0"?>
<methodResponse><params><param><value><array><data>
  <value><int>1</int></value>
  <value><string>current system state</string></value>
  <value><array><data>
    <value><array><data>
      <value><array><data>
        <value><string>/scan</string></value>
        <value><array><data><value><string>/urg_node</string></value></data></array></value>
      </data></array></value>
      <value><array><data>
        <value><string>/odom</string></value>
        <value><array><data><value><string>/base_controller</string></value></data></array></value>
      </data></array></value>
    </data></array></value>
    <value><array><data>
      <value><array><data>
        <value><string>/scan</string></value>
        <value><array><data><value><string>/slam_gmapping</string></value></data></array></value>
      </data></array></value>
    </data></array></value>
    <value><array><data></data></array></value>
  </data></array></value>
</data></array></value></param></params></methodResponse>"#
                } else {
                    r#"<?xml version="1.0"?>
<methodResponse><params><param><value><array><data>
  <value><int>1</int></value>
  <value><string>topic types</string></value>
  <value><array><data>
    <value><array><data><value><string>/scan</string></value><value><string>sensor_msgs/LaserScan</string></value></data></array></value>
    <value><array><data><value><string>/odom</string></value><value><string>nav_msgs/Odometry</string></value></data></array></value>
  </data></array></value>
</data></array></value></param></params></methodResponse>"#
                };
                let resp = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{xml}",
                    xml.len()
                );
                let _ = stream.write_all(resp.as_bytes());
                let _ = stream.flush();
            }
        });

        let bridge = Ros1BridgeService::default();
        let status = bridge.connect(&format!("http://{addr}"));
        server_jh.join().expect("mock xmlrpc join");

        assert!(status.connected, "err: {:?}", status.last_error);
        assert_eq!(status.mode, "xmlrpc_tcpros");
        assert!(status.nodes.contains(&"/urg_node".to_string()));
        assert!(status.nodes.contains(&"/base_controller".to_string()));
        assert!(status.nodes.contains(&"/slam_gmapping".to_string()));
        assert_eq!(status.topics.len(), 2);
        let scan = status.topics.iter().find(|t| t.topic == "/scan").unwrap();
        assert_eq!(scan.msg_type, "sensor_msgs/LaserScan");
        assert_eq!(scan.publishers, vec!["/urg_node".to_string()]);
        assert_eq!(scan.subscribers, vec!["/slam_gmapping".to_string()]);
    }

    #[test]
    fn offline_master_fails_fast_cleanly() {
        let closed_port = {
            let l = TcpListener::bind("127.0.0.1:0").unwrap();
            l.local_addr().unwrap().port()
        };
        let bridge = Ros1BridgeService::default();
        let t0 = Instant::now();
        let st = bridge.connect(&format!("http://127.0.0.1:{closed_port}"));
        assert!(!st.connected);
        assert!(st.last_error.is_some());
        assert!(t0.elapsed() < Duration::from_millis(1500));
    }

    #[test]
    fn live_tcpros_subscriber_end_to_end_laserscan_and_custom_msg() {
        // 1. Mock TCPROS publisher #1: sensor_msgs/LaserScan
        let scan_tcp = TcpListener::bind("127.0.0.1:0").expect("bind scan tcpros");
        let scan_port = scan_tcp.local_addr().unwrap().port();
        let scan_pub_jh = thread::spawn(move || {
            let (mut s, _) = scan_tcp.accept().expect("accept scan sub");
            let req = read_tcpros_header(&mut s).expect("read scan req hdr");
            assert_eq!(req["topic"], "/scan");
            assert_eq!(req["callerid"], "/robostudio");
            let resp = encode_tcpros_header(&[
                ("callerid", "/urg_node"),
                ("topic", "/scan"),
                ("type", "sensor_msgs/LaserScan"),
                ("md5sum", "90c7ef2dc6895d81024acba2ac42f369"),
            ]);
            s.write_all(&resp).unwrap();

            for seq in 0..3u32 {
                let mut w = Ros1Writer::new();
                w.write_header(seq, 100 + seq, 0, "laser_link");
                w.write_f32(-0.5);
                w.write_f32(0.5);
                w.write_f32(0.25);
                w.write_f32(0.001);
                w.write_f32(0.1);
                w.write_f32(0.1);
                w.write_f32(20.0);
                w.write_f32_slice(&[2.0, 2.5, 3.0, 2.5, 2.0]);
                w.write_f32_slice(&[0.8, 0.7, 0.9, 0.7, 0.8]);
                let body = w.finish();
                s.write_all(&(body.len() as u32).to_le_bytes()).unwrap();
                s.write_all(&body).unwrap();
            }
            s.flush().unwrap();
        });

        // 2. Mock TCPROS publisher #2: custom dynamic ROS 1 .msg (WheelDiag)
        let diag_tcp = TcpListener::bind("127.0.0.1:0").expect("bind diag tcpros");
        let diag_port = diag_tcp.local_addr().unwrap().port();
        let diag_pub_jh = thread::spawn(move || {
            let (mut s, _) = diag_tcp.accept().expect("accept diag sub");
            let req = read_tcpros_header(&mut s).expect("read diag req hdr");
            assert_eq!(req["topic"], "/wheel_diag");
            let resp = encode_tcpros_header(&[
                ("callerid", "/wheel_node"),
                ("topic", "/wheel_diag"),
                ("type", DEMO_WHEEL_DIAG_TYPE),
                ("md5sum", "abcdef0123456789abcdef0123456789"),
                ("message_definition", DEMO_WHEEL_DIAG_DEF),
            ]);
            s.write_all(&resp).unwrap();

            for seq in 0..2u32 {
                let mut w = Ros1Writer::new();
                w.write_header(seq, 200 + seq, 0, "base_link");
                w.write_f32(12.5); // left_rpm
                w.write_f32(12.8); // right_rpm
                w.write_f32(48.6 + seq as f32 * 0.1); // bus_voltage
                w.write_f32(41.2); // motor_temp_c
                w.write_f32(0.03); // slip_ratio
                w.write_string("nominal"); // mode
                let body = w.finish();
                s.write_all(&(body.len() as u32).to_le_bytes()).unwrap();
                s.write_all(&body).unwrap();
            }
            s.flush().unwrap();
        });

        // 3. Mock Publisher Slave XML-RPC server handling `requestTopic` for both topics
        let slave_http = TcpListener::bind("127.0.0.1:0").expect("bind slave xmlrpc");
        let slave_addr = slave_http.local_addr().unwrap();
        let slave_jh = thread::spawn(move || {
            for _ in 0..2 {
                let (mut s, _) = slave_http.accept().expect("accept slave");
                let mut buf = [0u8; 4096];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                assert!(req.contains("<methodName>requestTopic</methodName>"));
                assert!(req.contains("<string>TCPROS</string>"));
                let port = if req.contains("<string>/scan</string>") {
                    scan_port
                } else {
                    diag_port
                };
                let xml = format!(
                    r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                    <value><int>1</int></value>
                    <value><string>ready</string></value>
                    <value><array><data>
                      <value><string>TCPROS</string></value>
                      <value><string>127.0.0.1</string></value>
                      <value><int>{port}</int></value>
                    </data></array></value>
                    </data></array></value></param></params></methodResponse>"#
                );
                let resp = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{xml}",
                    xml.len()
                );
                let _ = s.write_all(resp.as_bytes());
                let _ = s.flush();
            }
        });

        // 4. Mock ROS 1 Master XML-RPC server handling getSystemState, getTopicTypes & lookupNode
        let master_http = TcpListener::bind("127.0.0.1:0").expect("bind master xmlrpc");
        let master_addr = master_http.local_addr().unwrap();
        let slave_uri = format!("http://{slave_addr}/");
        let master_jh = thread::spawn(move || {
            for _ in 0..4 {
                let (mut s, _) = master_http.accept().expect("accept master");
                let mut buf = [0u8; 4096];
                let n = s.read(&mut buf).unwrap_or(0);
                let req = String::from_utf8_lossy(&buf[..n]);
                let xml = if req.contains("<methodName>getSystemState</methodName>") {
                    r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                    <value><int>1</int></value><value><string>ok</string></value>
                    <value><array><data>
                      <value><array><data>
                        <value><array><data><value><string>/scan</string></value><value><array><data><value><string>/urg_node</string></value></data></array></value></data></array></value>
                        <value><array><data><value><string>/wheel_diag</string></value><value><array><data><value><string>/wheel_node</string></value></data></array></value></data></array></value>
                      </data></array></value>
                      <value><array><data></data></array></value>
                      <value><array><data></data></array></value>
                    </data></array></value>
                    </data></array></value></param></params></methodResponse>"#.to_string()
                } else if req.contains("<methodName>getTopicTypes</methodName>") {
                    format!(
                        r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                        <value><int>1</int></value><value><string>ok</string></value>
                        <value><array><data>
                          <value><array><data><value><string>/scan</string></value><value><string>sensor_msgs/LaserScan</string></value></data></array></value>
                          <value><array><data><value><string>/wheel_diag</string></value><value><string>{DEMO_WHEEL_DIAG_TYPE}</string></value></data></array></value>
                        </data></array></value>
                        </data></array></value></param></params></methodResponse>"#
                    )
                } else {
                    assert!(req.contains("<methodName>lookupNode</methodName>"));
                    format!(
                        r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                        <value><int>1</int></value><value><string>node api</string></value>
                        <value><string>{slave_uri}</string></value>
                        </data></array></value></param></params></methodResponse>"#
                    )
                };
                let resp = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{xml}",
                    xml.len()
                );
                let _ = s.write_all(resp.as_bytes());
                let _ = s.flush();
            }
        });

        let bridge = Ros1BridgeService::default();
        let st = bridge.connect(&format!("http://{master_addr}"));
        assert!(st.connected, "connect err: {:?}", st.last_error);

        let sub1 = bridge
            .subscribe_topic("/scan", "sensor_msgs/LaserScan")
            .expect("subscribe /scan");
        assert!(sub1.active);
        assert_eq!(sub1.tcpros_port, scan_port);
        assert_eq!(sub1.msg_type, "sensor_msgs/LaserScan");

        let sub2 = bridge
            .subscribe_topic("/wheel_diag", DEMO_WHEEL_DIAG_TYPE)
            .expect("subscribe /wheel_diag");
        assert!(sub2.active);
        assert_eq!(sub2.tcpros_port, diag_port);

        // Wait up to 2s for background readers to consume all frames
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            let cur = bridge.status();
            let c1 = cur.topics.iter().find(|t| t.topic == "/scan").map_or(0, |t| t.msg_count);
            let c2 = cur
                .topics
                .iter()
                .find(|t| t.topic == "/wheel_diag")
                .map_or(0, |t| t.msg_count);
            if c1 >= 3 && c2 >= 2 {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }

        let cur = bridge.status();
        let scan_info = cur.topics.iter().find(|t| t.topic == "/scan").unwrap();
        let diag_info = cur.topics.iter().find(|t| t.topic == "/wheel_diag").unwrap();
        assert_eq!(scan_info.msg_count, 3);
        assert_eq!(diag_info.msg_count, 2);

        let latest_pts = bridge.latest_points();
        assert_eq!(latest_pts.len(), 5);
        let latest_sc = bridge.latest_scalars();
        assert!(
            (latest_sc.get("ros1/wheeldiag.bus_voltage").copied().unwrap_or(0.0) - 48.7).abs()
                < 1e-3,
            "scalars: {latest_sc:?}"
        );
        assert!(
            (latest_sc.get("ros1/wheeldiag.left_rpm").copied().unwrap_or(0.0) - 12.5).abs()
                < 1e-3,
            "scalars: {latest_sc:?}"
        );

        let (drained_pts, drained_scalars) = bridge.drain_live_events();
        assert_eq!(drained_pts.len(), 15); // 3 scans * 5 rays
        assert!(!drained_scalars.is_empty());
        let (pts2, sc2) = bridge.drain_live_events();
        assert!(pts2.is_empty() && sc2.is_empty());

        assert!(bridge.unsubscribe_topic("/scan"));
        assert!(bridge.unsubscribe_topic("/wheel_diag"));
        scan_pub_jh.join().unwrap();
        diag_pub_jh.join().unwrap();
        slave_jh.join().unwrap();
        master_jh.join().unwrap();
    }
}
