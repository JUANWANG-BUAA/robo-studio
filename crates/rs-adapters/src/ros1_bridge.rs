//! Native Pure-Std ROS 1 Master XML-RPC + TCPROS Client (`ros1_bridge`).
//!
//! Zero external `rospy`/`roscpp`/HTTP/XML dependencies — uses `std::net::TcpStream` directly:
//! - Calls `getSystemState` and `getTopicTypes` via HTTP/1.1 `POST /RPC2` (`Content-Type: text/xml`)
//!   against any ROS 1 Master URI (e.g., `http://127.0.0.1:11311`) with a tight 600ms timeout so
//!   offline ROS Masters fail fast cleanly without blocking the server.
//! - Implements pure-std TCPROS connection header serialization/deserialization
//!   (`encode_tcpros_header` / `decode_tcpros_header` / `read_tcpros_header`).
//! - Exposes thread-safe [`Ros1BridgeService`] tracking live discovery state and loaded `.bag` files.

use std::collections::{BTreeMap, BTreeSet};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde::{Deserialize, Serialize};

pub const DEFAULT_ROS1_MASTER_URI: &str = "http://127.0.0.1:11311";
const XMLRPC_TIMEOUT: Duration = Duration::from_millis(600);
const MAX_XMLRPC_RESPONSE_BYTES: usize = 2 * 1024 * 1024;
const MAX_TCPROS_HEADER_BYTES: usize = 1024 * 1024;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1TopicInfo {
    pub topic: String,
    pub msg_type: String,
    #[serde(default)]
    pub publishers: Vec<String>,
    #[serde(default)]
    pub subscribers: Vec<String>,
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

// ---------------------------------------------------------------------------
// Pure-Std TCPROS Connection Header Codec
// ---------------------------------------------------------------------------

/// Encodes a TCPROS connection header:
/// `4-byte LE total_body_len` followed by repeated `(4-byte LE field_len + "key=value")`.
pub fn encode_tcpros_header(fields: &[(&str, &str)]) -> Vec<u8> {
    let mut body = Vec::new();
    for (k, v) in fields {
        let len = (k.len() + 1 + v.len()) as u32;
        body.extend_from_slice(&len.to_le_bytes());
        body.extend_from_slice(k.as_bytes());
        body.push(b'=');
        body.extend_from_slice(v.as_bytes());
    }
    let mut out = Vec::with_capacity(4 + body.len());
    out.extend_from_slice(&(body.len() as u32).to_le_bytes());
    out.extend_from_slice(&body);
    out
}

/// Decodes a TCPROS connection header frame from a byte slice.
pub fn decode_tcpros_header(bytes: &[u8]) -> Result<BTreeMap<String, String>, String> {
    if bytes.len() < 4 {
        return Err("TCPROS header too short (< 4 bytes)".to_string());
    }
    let total_len = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as usize;
    if total_len > MAX_TCPROS_HEADER_BYTES {
        return Err(format!("TCPROS header length {total_len} exceeds limit"));
    }
    if bytes.len() < 4 + total_len {
        return Err(format!(
            "TCPROS header truncated: expected {} body bytes, got {}",
            total_len,
            bytes.len() - 4
        ));
    }
    parse_tcpros_body(&bytes[4..4 + total_len])
}

/// Reads and decodes a TCPROS connection header directly from any `Read` stream.
pub fn read_tcpros_header<R: Read>(reader: &mut R) -> Result<BTreeMap<String, String>, String> {
    let mut len_buf = [0u8; 4];
    reader
        .read_exact(&mut len_buf)
        .map_err(|e| format!("TCPROS header len read failed: {e}"))?;
    let total_len = u32::from_le_bytes(len_buf) as usize;
    if total_len > MAX_TCPROS_HEADER_BYTES {
        return Err(format!("TCPROS header length {total_len} exceeds limit"));
    }
    let mut body = vec![0u8; total_len];
    reader
        .read_exact(&mut body)
        .map_err(|e| format!("TCPROS header body read failed: {e}"))?;
    parse_tcpros_body(&body)
}

fn parse_tcpros_body(body: &[u8]) -> Result<BTreeMap<String, String>, String> {
    let mut map = BTreeMap::new();
    let mut pos = 0usize;
    while pos < body.len() {
        if pos + 4 > body.len() {
            return Err(format!("TCPROS field length truncated at offset {pos}"));
        }
        let field_len =
            u32::from_le_bytes([body[pos], body[pos + 1], body[pos + 2], body[pos + 3]]) as usize;
        pos += 4;
        if pos + field_len > body.len() {
            return Err(format!(
                "TCPROS field truncated at offset {pos} (need {field_len}, remain {})",
                body.len().saturating_sub(pos)
            ));
        }
        let raw = &body[pos..pos + field_len];
        pos += field_len;
        let Some(eq) = raw.iter().position(|&b| b == b'=') else {
            return Err("TCPROS field missing '=' separator".to_string());
        };
        let key = String::from_utf8_lossy(&raw[..eq]).into_owned();
        let val = String::from_utf8_lossy(&raw[eq + 1..]).into_owned();
        map.insert(key, val);
    }
    Ok(map)
}

// ---------------------------------------------------------------------------
// Pure-Std HTTP/1.1 + XML-RPC Client for ROS 1 Master
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
enum XmlRpcValue {
    String(String),
    Int(i64),
    Bool(bool),
    Double(f64),
    Array(Vec<XmlRpcValue>),
}

impl XmlRpcValue {
    fn as_str(&self) -> Option<&str> {
        match self {
            XmlRpcValue::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    fn as_i64(&self) -> Option<i64> {
        match self {
            XmlRpcValue::Int(n) => Some(*n),
            _ => None,
        }
    }

    fn as_array(&self) -> Option<&[XmlRpcValue]> {
        match self {
            XmlRpcValue::Array(a) => Some(a.as_slice()),
            _ => None,
        }
    }
}

fn parse_master_uri(uri: &str) -> Result<(String, u16, String), String> {
    let trimmed = uri.trim();
    if trimmed.is_empty() {
        return Err("ROS 1 master_uri must not be empty".to_string());
    }
    let rest = trimmed
        .strip_prefix("http://")
        .or_else(|| trimmed.strip_prefix("HTTP://"))
        .unwrap_or(trimmed);
    let (host_port, path) = match rest.split_once('/') {
        Some((hp, p)) => (hp, format!("/{p}")),
        None => (rest, "/RPC2".to_string()),
    };
    let clean_path = if path == "/" {
        "/RPC2".to_string()
    } else {
        path
    };
    let (host, port) = match host_port.rsplit_once(':') {
        Some((h, p_str)) if !h.is_empty() => {
            let port = p_str
                .parse::<u16>()
                .map_err(|_| format!("invalid ROS 1 master port in '{uri}'"))?;
            (h.to_string(), port)
        }
        _ => (host_port.to_string(), 11311),
    };
    if host.is_empty() {
        return Err(format!("missing host in master_uri '{uri}'"));
    }
    Ok((host, port, clean_path))
}

fn xml_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn xml_unescape(s: &str) -> String {
    s.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", "\"")
        .replace("&apos;", "'")
        .replace("&amp;", "&")
}

fn decode_chunked_body(raw: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    while pos < raw.len() {
        let Some(crlf) = raw[pos..].windows(2).position(|w| w == b"\r\n") else {
            break;
        };
        let size_str = std::str::from_utf8(&raw[pos..pos + crlf])
            .unwrap_or("")
            .split(';')
            .next()
            .unwrap_or("")
            .trim();
        let chunk_len = usize::from_str_radix(size_str, 16)
            .map_err(|_| format!("invalid HTTP chunk size '{size_str}'"))?;
        pos += crlf + 2;
        if chunk_len == 0 {
            break;
        }
        if pos + chunk_len > raw.len() {
            return Err("truncated HTTP chunked response".to_string());
        }
        out.extend_from_slice(&raw[pos..pos + chunk_len]);
        pos += chunk_len;
        if pos + 2 <= raw.len() && &raw[pos..pos + 2] == b"\r\n" {
            pos += 2;
        }
    }
    Ok(out)
}

fn xmlrpc_call(
    master_uri: &str,
    method: &str,
    caller_id: &str,
    timeout: Duration,
) -> Result<XmlRpcValue, String> {
    let (host, port, path) = parse_master_uri(master_uri)?;
    let addrs: Vec<_> = (host.as_str(), port)
        .to_socket_addrs()
        .map_err(|e| format!("failed to resolve ROS 1 master '{host}:{port}': {e}"))?
        .collect();
    let sock_addr = *addrs
        .first()
        .ok_or_else(|| format!("no socket address resolved for '{host}:{port}'"))?;

    let mut stream = TcpStream::connect_timeout(&sock_addr, timeout)
        .map_err(|e| format!("ROS 1 master connect to {host}:{port} failed: {e}"))?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));
    let _ = stream.set_nodelay(true);

    let xml_body = format!(
        "<?xml version=\"1.0\"?>\
         <methodCall>\
         <methodName>{}</methodName>\
         <params><param><value><string>{}</string></value></param></params>\
         </methodCall>",
        xml_escape(method),
        xml_escape(caller_id)
    );
    let http_req = format!(
        "POST {path} HTTP/1.1\r\n\
         Host: {host}:{port}\r\n\
         User-Agent: RoboStudio-ROS1/0.4\r\n\
         Content-Type: text/xml\r\n\
         Content-Length: {}\r\n\
         Connection: close\r\n\r\n\
         {xml_body}",
        xml_body.len()
    );
    stream
        .write_all(http_req.as_bytes())
        .map_err(|e| format!("ROS 1 XML-RPC write failed: {e}"))?;
    stream
        .flush()
        .map_err(|e| format!("ROS 1 XML-RPC flush failed: {e}"))?;

    let mut resp = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    loop {
        match stream.read(&mut tmp) {
            Ok(0) => break,
            Ok(n) => {
                if resp.len() + n > MAX_XMLRPC_RESPONSE_BYTES {
                    return Err("ROS 1 XML-RPC response exceeds 2 MB limit".to_string());
                }
                resp.extend_from_slice(&tmp[..n]);
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                if resp.is_empty() {
                    return Err(format!("ROS 1 XML-RPC read timed out ({host}:{port})"));
                }
                break;
            }
            Err(e) => return Err(format!("ROS 1 XML-RPC read error: {e}")),
        }
    }

    let hdr_end = resp
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "malformed HTTP response from ROS 1 master".to_string())?;
    let hdr_str = String::from_utf8_lossy(&resp[..hdr_end]);
    let status_line = hdr_str.lines().next().unwrap_or("");
    let status_code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    if !(200..300).contains(&status_code) {
        return Err(format!(
            "ROS 1 master returned HTTP {status_code} for {method}"
        ));
    }

    let is_chunked = hdr_str
        .to_ascii_lowercase()
        .contains("transfer-encoding: chunked");
    let raw_body = &resp[hdr_end + 4..];
    let body_bytes = if is_chunked {
        decode_chunked_body(raw_body)?
    } else {
        raw_body.to_vec()
    };
    let xml_str = String::from_utf8_lossy(&body_bytes);
    parse_xmlrpc_method_response(&xml_str)
}

// ---------------------------------------------------------------------------
// Minimal Recursive XML-RPC <methodResponse> Parser
// ---------------------------------------------------------------------------

struct XmlCursor<'a> {
    s: &'a str,
    pos: usize,
}

impl<'a> XmlCursor<'a> {
    fn new(s: &'a str) -> Self {
        Self { s, pos: 0 }
    }

    fn rest(&self) -> &'a str {
        &self.s[self.pos..]
    }

    fn skip_ws(&mut self) {
        while let Some(ch) = self.rest().chars().next() {
            if ch.is_whitespace() {
                self.pos += ch.len_utf8();
            } else {
                break;
            }
        }
    }

    fn find_and_enter(&mut self, tag: &str) -> bool {
        let open = format!("<{tag}");
        if let Some(idx) = self.rest().find(&open) {
            let after_open = self.pos + idx + open.len();
            if let Some(gt) = self.s[after_open..].find('>') {
                self.pos = after_open + gt + 1;
                return true;
            }
        }
        false
    }

    fn read_tag_name(&mut self) -> Option<(String, bool, bool)> {
        self.skip_ws();
        if !self.rest().starts_with('<') {
            return None;
        }
        let start = self.pos;
        let gt_rel = self.rest().find('>')?;
        let raw_inside = self.s[start + 1..start + gt_rel].trim();
        self.pos = start + gt_rel + 1;

        if raw_inside.starts_with('?') || raw_inside.starts_with('!') {
            return self.read_tag_name();
        }
        let is_close = raw_inside.starts_with('/');
        let is_self_close = raw_inside.ends_with('/');
        let clean = raw_inside
            .trim_start_matches('/')
            .trim_end_matches('/')
            .split_whitespace()
            .next()
            .unwrap_or("")
            .to_string();
        Some((clean, is_close, is_self_close))
    }

    fn read_text_until_close(&mut self, close_tag: &str) -> Result<String, String> {
        let needle = format!("</{close_tag}>");
        let Some(idx) = self.rest().find(&needle) else {
            return Err(format!("missing closing tag </{close_tag}> in XML-RPC"));
        };
        let text = &self.s[self.pos..self.pos + idx];
        self.pos += idx + needle.len();
        Ok(xml_unescape(text))
    }

    fn parse_value(&mut self, depth: usize) -> Result<XmlRpcValue, String> {
        if depth > 24 {
            return Err("XML-RPC nesting depth exceeded".to_string());
        }
        self.skip_ws();
        if !self.rest().starts_with('<') {
            // Bare string value inside <value>...</value>
            let text = self.read_text_until_close("value")?;
            return Ok(XmlRpcValue::String(text));
        }

        // Check for immediate </value> (empty string)
        if self.rest().starts_with("</value>") {
            self.pos += "</value>".len();
            return Ok(XmlRpcValue::String(String::new()));
        }

        let Some((tag, is_close, is_self_close)) = self.read_tag_name() else {
            return Err("unexpected EOF inside XML-RPC <value>".to_string());
        };
        if is_close && tag == "value" {
            return Ok(XmlRpcValue::String(String::new()));
        }

        let val = match tag.as_str() {
            "string" => {
                let s = if is_self_close {
                    String::new()
                } else {
                    self.read_text_until_close("string")?
                };
                XmlRpcValue::String(s)
            }
            "i4" | "int" | "i8" => {
                let txt = if is_self_close {
                    "0".to_string()
                } else {
                    self.read_text_until_close(&tag)?
                };
                let n = txt.trim().parse::<i64>().unwrap_or(0);
                XmlRpcValue::Int(n)
            }
            "boolean" => {
                let txt = if is_self_close {
                    "0".to_string()
                } else {
                    self.read_text_until_close("boolean")?
                };
                XmlRpcValue::Bool(txt.trim() == "1" || txt.trim().eq_ignore_ascii_case("true"))
            }
            "double" => {
                let txt = if is_self_close {
                    "0".to_string()
                } else {
                    self.read_text_until_close("double")?
                };
                XmlRpcValue::Double(txt.trim().parse::<f64>().unwrap_or(0.0))
            }
            "array" => {
                let mut items = Vec::new();
                if !is_self_close {
                    // Find <data> ... </data> then </array>
                    loop {
                        self.skip_ws();
                        if self.rest().is_empty() {
                            return Err("unterminated XML-RPC <array>".to_string());
                        }
                        let Some((t, close, self_close)) = self.read_tag_name() else {
                            return Err("malformed XML-RPC <array>".to_string());
                        };
                        if close && t == "array" {
                            break;
                        }
                        if t == "data" && !close && !self_close {
                            loop {
                                self.skip_ws();
                                if self.rest().is_empty() {
                                    return Err("unterminated XML-RPC <data>".to_string());
                                }
                                let Some((it, iclose, iself)) = self.read_tag_name() else {
                                    return Err("malformed XML-RPC <data>".to_string());
                                };
                                if iclose && it == "data" {
                                    break;
                                }
                                if it == "value" && !iclose {
                                    if iself {
                                        items.push(XmlRpcValue::String(String::new()));
                                    } else {
                                        items.push(self.parse_value(depth + 1)?);
                                    }
                                }
                            }
                        }
                    }
                }
                XmlRpcValue::Array(items)
            }
            other => {
                if !is_self_close {
                    let _ = self.read_text_until_close(other);
                }
                XmlRpcValue::String(String::new())
            }
        };

        // Consume closing </value>
        self.skip_ws();
        if let Some(idx) = self.rest().find("</value>") {
            self.pos += idx + "</value>".len();
        }
        Ok(val)
    }
}

fn parse_xmlrpc_method_response(xml: &str) -> Result<XmlRpcValue, String> {
    if xml.contains("<fault>") {
        return Err("ROS 1 XML-RPC master returned a <fault> response".to_string());
    }
    let mut cur = XmlCursor::new(xml);
    if !cur.find_and_enter("methodResponse") {
        return Err("XML-RPC response missing <methodResponse>".to_string());
    }
    if !cur.find_and_enter("value") {
        return Err("XML-RPC response missing <value>".to_string());
    }
    cur.parse_value(0)
}

fn query_ros1_master(master_uri: &str) -> Result<(Vec<String>, Vec<Ros1TopicInfo>), String> {
    let sys_state = xmlrpc_call(master_uri, "getSystemState", "/robostudio", XMLRPC_TIMEOUT)?;
    let topic_types = xmlrpc_call(master_uri, "getTopicTypes", "/robostudio", XMLRPC_TIMEOUT)?;

    let mut nodes: BTreeSet<String> = BTreeSet::new();
    let mut topic_map: BTreeMap<String, Ros1TopicInfo> = BTreeMap::new();

    // getTopicTypes returns [code, statusMessage, [[topic, type], ...]]
    if let Some(arr) = topic_types.as_array() {
        let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
        if code != 1 {
            let msg = arr
                .get(1)
                .and_then(XmlRpcValue::as_str)
                .unwrap_or("unknown error");
            return Err(format!("ROS 1 getTopicTypes failed (code={code}): {msg}"));
        }
        if let Some(pairs) = arr.get(2).and_then(XmlRpcValue::as_array) {
            for item in pairs {
                if let Some(pair) = item.as_array() {
                    if let (Some(t), Some(ty)) = (
                        pair.first().and_then(XmlRpcValue::as_str),
                        pair.get(1).and_then(XmlRpcValue::as_str),
                    ) {
                        topic_map.insert(
                            t.to_string(),
                            Ros1TopicInfo {
                                topic: t.to_string(),
                                msg_type: ty.to_string(),
                                publishers: Vec::new(),
                                subscribers: Vec::new(),
                            },
                        );
                    }
                }
            }
        }
    }

    // getSystemState returns [code, statusMessage, [publishers, subscribers, services]]
    if let Some(arr) = sys_state.as_array() {
        let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
        if code != 1 {
            let msg = arr
                .get(1)
                .and_then(XmlRpcValue::as_str)
                .unwrap_or("unknown error");
            return Err(format!("ROS 1 getSystemState failed (code={code}): {msg}"));
        }
        if let Some(state) = arr.get(2).and_then(XmlRpcValue::as_array) {
            // publishers: [[topic, [node1, node2, ...]], ...]
            if let Some(pubs) = state.first().and_then(XmlRpcValue::as_array) {
                for entry in pubs {
                    if let Some(pair) = entry.as_array() {
                        if let Some(topic) = pair.first().and_then(XmlRpcValue::as_str) {
                            let mut pub_nodes = Vec::new();
                            if let Some(nlist) = pair.get(1).and_then(XmlRpcValue::as_array) {
                                for n in nlist {
                                    if let Some(ns) = n.as_str() {
                                        nodes.insert(ns.to_string());
                                        pub_nodes.push(ns.to_string());
                                    }
                                }
                            }
                            let info = topic_map
                                .entry(topic.to_string())
                                .or_insert_with(|| Ros1TopicInfo {
                                    topic: topic.to_string(),
                                    msg_type: "unknown".to_string(),
                                    publishers: Vec::new(),
                                    subscribers: Vec::new(),
                                });
                            info.publishers = pub_nodes;
                        }
                    }
                }
            }
            // subscribers: [[topic, [node1, ...]], ...]
            if let Some(subs) = state.get(1).and_then(XmlRpcValue::as_array) {
                for entry in subs {
                    if let Some(pair) = entry.as_array() {
                        if let Some(topic) = pair.first().and_then(XmlRpcValue::as_str) {
                            let mut sub_nodes = Vec::new();
                            if let Some(nlist) = pair.get(1).and_then(XmlRpcValue::as_array) {
                                for n in nlist {
                                    if let Some(ns) = n.as_str() {
                                        nodes.insert(ns.to_string());
                                        sub_nodes.push(ns.to_string());
                                    }
                                }
                            }
                            let info = topic_map
                                .entry(topic.to_string())
                                .or_insert_with(|| Ros1TopicInfo {
                                    topic: topic.to_string(),
                                    msg_type: "unknown".to_string(),
                                    publishers: Vec::new(),
                                    subscribers: Vec::new(),
                                });
                            info.subscribers = sub_nodes;
                        }
                    }
                }
            }
        }
    }

    Ok((nodes.into_iter().collect(), topic_map.into_values().collect()))
}

// ---------------------------------------------------------------------------
// Thread-Safe Ros1BridgeService
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct Ros1BridgeService {
    inner: Arc<Mutex<Ros1Status>>,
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
        }
    }

    pub fn status(&self) -> Ros1Status {
        self.inner.lock().unwrap().clone()
    }

    pub fn connect(&self, master_uri: &str) -> Ros1Status {
        let clean_uri = master_uri.trim().to_string();
        let res = query_ros1_master(&clean_uri);
        let mut guard = self.inner.lock().unwrap();
        guard.master_uri = clean_uri;
        guard.mode = "xmlrpc_tcpros".to_string();
        match res {
            Ok((nodes, topics)) => {
                guard.connected = true;
                guard.nodes = nodes;
                guard.topics = topics;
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
}

#[cfg(test)]
mod tests {
    use super::*;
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

        // Also test Read stream helper
        let mut cursor = std::io::Cursor::new(&encoded);
        let decoded_stream = read_tcpros_header(&mut cursor).expect("stream tcpros");
        assert_eq!(decoded_stream, decoded);

        // Reject truncated / malformed buffers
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
        let scan = status
            .topics
            .iter()
            .find(|t| t.topic == "/scan")
            .expect("/scan topic");
        assert_eq!(scan.msg_type, "sensor_msgs/LaserScan");
        assert_eq!(scan.publishers, vec!["/urg_node".to_string()]);
        assert_eq!(scan.subscribers, vec!["/slam_gmapping".to_string()]);
    }

    #[test]
    fn offline_master_fails_fast_cleanly() {
        // Reserve & drop a local port so nothing listens on it
        let closed_port = {
            let l = TcpListener::bind("127.0.0.1:0").unwrap();
            l.local_addr().unwrap().port()
        };
        let bridge = Ros1BridgeService::default();
        let t0 = Instant::now();
        let st = bridge.connect(&format!("http://127.0.0.1:{closed_port}"));
        assert!(!st.connected);
        assert!(st.last_error.is_some());
        assert!(
            t0.elapsed() < Duration::from_millis(1500),
            "expected fast failure, took {:?}",
            t0.elapsed()
        );
    }
}
