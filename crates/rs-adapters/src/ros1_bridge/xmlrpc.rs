//! Pure-std HTTP/1.1 + XML-RPC client & recursive `<methodResponse>` parser
//! for ROS 1 Master (`getSystemState`, `getTopicTypes`, `lookupNode`) and Slave
//! (`requestTopic`) APIs.

use std::collections::{BTreeMap, BTreeSet};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use super::{Ros1TopicInfo, XMLRPC_TIMEOUT};

const MAX_XMLRPC_RESPONSE_BYTES: usize = 2 * 1024 * 1024;

#[derive(Debug, Clone, PartialEq)]
pub(super) enum XmlRpcValue {
    String(String),
    Int(i64),
    Bool(bool),
    Double(f64),
    Array(Vec<XmlRpcValue>),
}

impl XmlRpcValue {
    pub(super) fn as_str(&self) -> Option<&str> {
        match self {
            XmlRpcValue::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub(super) fn as_i64(&self) -> Option<i64> {
        match self {
            XmlRpcValue::Int(n) => Some(*n),
            _ => None,
        }
    }

    pub(super) fn as_array(&self) -> Option<&[XmlRpcValue]> {
        match self {
            XmlRpcValue::Array(a) => Some(a.as_slice()),
            _ => None,
        }
    }
}

fn parse_http_uri(uri: &str) -> Result<(String, u16, String), String> {
    let trimmed = uri.trim();
    if trimmed.is_empty() {
        return Err("ROS 1 XML-RPC URI must not be empty".to_string());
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
                .map_err(|_| format!("invalid ROS 1 port in '{uri}'"))?;
            (h.to_string(), port)
        }
        _ => (host_port.to_string(), 11311),
    };
    if host.is_empty() {
        return Err(format!("missing host in URI '{uri}'"));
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

fn encode_xmlrpc_value(val: &XmlRpcValue, out: &mut String) {
    out.push_str("<value>");
    match val {
        XmlRpcValue::String(s) => {
            out.push_str("<string>");
            out.push_str(&xml_escape(s));
            out.push_str("</string>");
        }
        XmlRpcValue::Int(n) => {
            out.push_str(&format!("<int>{n}</int>"));
        }
        XmlRpcValue::Bool(b) => {
            out.push_str(if *b { "<boolean>1</boolean>" } else { "<boolean>0</boolean>" });
        }
        XmlRpcValue::Double(d) => {
            out.push_str(&format!("<double>{d}</double>"));
        }
        XmlRpcValue::Array(items) => {
            out.push_str("<array><data>");
            for item in items {
                encode_xmlrpc_value(item, out);
            }
            out.push_str("</data></array>");
        }
    }
    out.push_str("</value>");
}

pub(super) fn xmlrpc_call_params(
    endpoint_uri: &str,
    method: &str,
    params: &[XmlRpcValue],
    timeout: Duration,
) -> Result<XmlRpcValue, String> {
    let (host, port, path) = parse_http_uri(endpoint_uri)?;
    let addrs: Vec<_> = (host.as_str(), port)
        .to_socket_addrs()
        .map_err(|e| format!("failed to resolve ROS 1 endpoint '{host}:{port}': {e}"))?
        .collect();
    let sock_addr = *addrs
        .first()
        .ok_or_else(|| format!("no socket address resolved for '{host}:{port}'"))?;

    let mut stream = TcpStream::connect_timeout(&sock_addr, timeout)
        .map_err(|e| format!("ROS 1 XML-RPC connect to {host}:{port} failed: {e}"))?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));
    let _ = stream.set_nodelay(true);

    let mut xml_body = String::with_capacity(256);
    xml_body.push_str("<?xml version=\"1.0\"?><methodCall><methodName>");
    xml_body.push_str(&xml_escape(method));
    xml_body.push_str("</methodName><params>");
    for p in params {
        xml_body.push_str("<param>");
        encode_xmlrpc_value(p, &mut xml_body);
        xml_body.push_str("</param>");
    }
    xml_body.push_str("</params></methodCall>");

    let http_req = format!(
        "POST {path} HTTP/1.1\r\n\
         Host: {host}:{port}\r\n\
         User-Agent: RoboStudio-ROS1/0.6\r\n\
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
        .ok_or_else(|| "malformed HTTP response from ROS 1 endpoint".to_string())?;
    let hdr_str = String::from_utf8_lossy(&resp[..hdr_end]);
    let status_line = hdr_str.lines().next().unwrap_or("");
    let status_code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);
    if !(200..300).contains(&status_code) {
        return Err(format!(
            "ROS 1 endpoint returned HTTP {status_code} for {method}"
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

fn xmlrpc_call(
    master_uri: &str,
    method: &str,
    caller_id: &str,
    timeout: Duration,
) -> Result<XmlRpcValue, String> {
    xmlrpc_call_params(
        master_uri,
        method,
        &[XmlRpcValue::String(caller_id.to_string())],
        timeout,
    )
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
            let text = self.read_text_until_close("value")?;
            return Ok(XmlRpcValue::String(text));
        }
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
                XmlRpcValue::Int(txt.trim().parse::<i64>().unwrap_or(0))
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

        self.skip_ws();
        if let Some(idx) = self.rest().find("</value>") {
            self.pos += idx + "</value>".len();
        }
        Ok(val)
    }
}

fn parse_xmlrpc_method_response(xml: &str) -> Result<XmlRpcValue, String> {
    if xml.contains("<fault>") {
        return Err("ROS 1 XML-RPC endpoint returned a <fault> response".to_string());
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

pub(super) fn query_ros1_master(
    master_uri: &str,
) -> Result<(Vec<String>, Vec<Ros1TopicInfo>), String> {
    let sys_state = xmlrpc_call(master_uri, "getSystemState", "/robostudio", XMLRPC_TIMEOUT)?;
    let topic_types = xmlrpc_call(master_uri, "getTopicTypes", "/robostudio", XMLRPC_TIMEOUT)?;

    let mut nodes: BTreeSet<String> = BTreeSet::new();
    let mut topic_map: BTreeMap<String, Ros1TopicInfo> = BTreeMap::new();

    if let Some(arr) = topic_types.as_array() {
        let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
        if code != 1 {
            let msg = arr.get(1).and_then(XmlRpcValue::as_str).unwrap_or("unknown error");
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
                                msg_count: 0,
                            },
                        );
                    }
                }
            }
        }
    }

    if let Some(arr) = sys_state.as_array() {
        let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
        if code != 1 {
            let msg = arr.get(1).and_then(XmlRpcValue::as_str).unwrap_or("unknown error");
            return Err(format!("ROS 1 getSystemState failed (code={code}): {msg}"));
        }
        if let Some(state) = arr.get(2).and_then(XmlRpcValue::as_array) {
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
                            let info = topic_map.entry(topic.to_string()).or_insert_with(|| {
                                Ros1TopicInfo {
                                    topic: topic.to_string(),
                                    msg_type: "unknown".to_string(),
                                    publishers: Vec::new(),
                                    subscribers: Vec::new(),
                                    msg_count: 0,
                                }
                            });
                            info.publishers = pub_nodes;
                        }
                    }
                }
            }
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
                            let info = topic_map.entry(topic.to_string()).or_insert_with(|| {
                                Ros1TopicInfo {
                                    topic: topic.to_string(),
                                    msg_type: "unknown".to_string(),
                                    publishers: Vec::new(),
                                    subscribers: Vec::new(),
                                    msg_count: 0,
                                }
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

/// Calls ROS 1 Master `lookupNode("/robostudio", node_name)` -> publisher Slave XML-RPC URI.
pub(super) fn xmlrpc_lookup_node(master_uri: &str, node_name: &str) -> Result<String, String> {
    let resp = xmlrpc_call_params(
        master_uri,
        "lookupNode",
        &[
            XmlRpcValue::String("/robostudio".to_string()),
            XmlRpcValue::String(node_name.to_string()),
        ],
        XMLRPC_TIMEOUT,
    )?;
    let arr = resp
        .as_array()
        .ok_or_else(|| "lookupNode response was not an array".to_string())?;
    let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
    if code != 1 {
        let msg = arr.get(1).and_then(XmlRpcValue::as_str).unwrap_or("lookup failed");
        return Err(format!("lookupNode({node_name}) failed (code={code}): {msg}"));
    }
    arr.get(2)
        .and_then(XmlRpcValue::as_str)
        .map(str::to_string)
        .ok_or_else(|| format!("lookupNode({node_name}) missing URI string"))
}

/// Calls ROS 1 Publisher Slave `requestTopic("/robostudio", topic, [["TCPROS"]])`
/// and returns the negotiated `(tcpros_host, tcpros_port)`.
pub(super) fn xmlrpc_request_topic(
    publisher_uri: &str,
    topic: &str,
) -> Result<(String, u16), String> {
    let protocols = XmlRpcValue::Array(vec![XmlRpcValue::Array(vec![XmlRpcValue::String(
        "TCPROS".to_string(),
    )])]);
    let resp = xmlrpc_call_params(
        publisher_uri,
        "requestTopic",
        &[
            XmlRpcValue::String("/robostudio".to_string()),
            XmlRpcValue::String(topic.to_string()),
            protocols,
        ],
        XMLRPC_TIMEOUT,
    )?;
    let arr = resp
        .as_array()
        .ok_or_else(|| "requestTopic response was not an array".to_string())?;
    let code = arr.first().and_then(XmlRpcValue::as_i64).unwrap_or(0);
    if code != 1 {
        let msg = arr.get(1).and_then(XmlRpcValue::as_str).unwrap_or("requestTopic rejected");
        return Err(format!("requestTopic({topic}) failed (code={code}): {msg}"));
    }
    let proto = arr
        .get(2)
        .and_then(XmlRpcValue::as_array)
        .ok_or_else(|| "requestTopic missing protocol tuple".to_string())?;
    let proto_name = proto.first().and_then(XmlRpcValue::as_str).unwrap_or("");
    if proto_name != "TCPROS" {
        return Err(format!(
            "unsupported ROS 1 transport '{proto_name}' (expected TCPROS)"
        ));
    }
    let host = proto
        .get(1)
        .and_then(XmlRpcValue::as_str)
        .ok_or_else(|| "requestTopic missing TCPROS host".to_string())?
        .to_string();
    let port_i64 = proto
        .get(2)
        .and_then(XmlRpcValue::as_i64)
        .ok_or_else(|| "requestTopic missing TCPROS port".to_string())?;
    if !(1..=65535).contains(&port_i64) {
        return Err(format!("invalid TCPROS port {port_i64}"));
    }
    Ok((host, port_i64 as u16))
}
