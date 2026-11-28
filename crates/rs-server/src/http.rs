//! Pure-std HTTP/1.1 transport layer: request parsing, response serialization,
//! query/URL/hex helpers, MIME detection, and embedded SPA static serving.
//!
//! Zero business logic lives in this module.

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::Serialize;

mod embedded_static {
    include!(concat!(env!("OUT_DIR"), "/embedded_static.rs"));
}

pub const MAX_HTTP_REQ_BYTES: usize = 2 * 1024 * 1024;
pub const MAX_VIDEO_INGEST_BYTES: usize = 8 * 1024 * 1024;
pub const MAX_UPLOAD_REQ_BYTES: usize = 16 * 1024 * 1024;
pub const MAX_URDF_ASSET_UPLOAD_BYTES: usize = 32 * 1024 * 1024;

pub struct HttpRequest {
    pub method: String,
    pub path: String,
    pub query: String,
    pub headers: HashMap<String, String>,
    pub body: Vec<u8>,
}

pub enum ReadHttpError {
    Io,
    PayloadTooLarge(usize),
}

pub fn max_body_limit_for_path(path: &str) -> usize {
    if path == "/api/urdf/assets/upload" {
        MAX_URDF_ASSET_UPLOAD_BYTES
    } else if path == "/api/datasets/upload" || path == "/api/ingest/points" {
        MAX_UPLOAD_REQ_BYTES
    } else if path == "/api/ingest/video" {
        MAX_VIDEO_INGEST_BYTES
    } else {
        MAX_HTTP_REQ_BYTES
    }
}

pub fn read_http_request(stream: &mut TcpStream) -> Result<HttpRequest, ReadHttpError> {
    let mut buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    let header_end;

    loop {
        let n = stream.read(&mut tmp).map_err(|_| ReadHttpError::Io)?;
        if n == 0 {
            return Err(ReadHttpError::Io);
        }
        buf.extend_from_slice(&tmp[..n]);
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            header_end = pos;
            break;
        }
        if buf.len() > 64 * 1024 {
            return Err(ReadHttpError::Io);
        }
    }

    let header_str = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_str.split("\r\n");
    let req_line = lines.next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_ascii_uppercase();
    let raw_target = parts.next().unwrap_or("/");
    let (path, query) = match raw_target.split_once('?') {
        Some((p, q)) => (p.to_string(), q.to_string()),
        None => (raw_target.to_string(), String::new()),
    };

    let mut headers = HashMap::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }

    let max_body = max_body_limit_for_path(&path);
    let content_len: usize = headers
        .get("content-length")
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(0);
    if content_len > max_body {
        return Err(ReadHttpError::PayloadTooLarge(max_body));
    }

    if content_len > 256 * 1024 {
        let _ = stream.set_read_timeout(Some(Duration::from_secs(15)));
    }

    let mut body = Vec::with_capacity(content_len);
    body.extend_from_slice(&buf[header_end + 4..]);
    let mut chunk_buf = [0u8; 16384];
    while body.len() < content_len {
        let n = stream.read(&mut chunk_buf).map_err(|_| ReadHttpError::Io)?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&chunk_buf[..n]);
    }
    body.truncate(content_len);

    Ok(HttpRequest {
        method,
        path,
        query,
        headers,
        body,
    })
}

pub fn status_reason(code: u16) -> &'static str {
    match code {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        404 => "Not Found",
        413 => "Payload Too Large",
        500 => "Internal Server Error",
        502 => "Bad Gateway",
        503 => "Service Unavailable",
        _ => "OK",
    }
}

pub fn send_cors_preflight(stream: &mut TcpStream) {
    let resp = "HTTP/1.1 204 No Content\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type, Authorization, X-Filename, X-Asset-Path\r\n\
         Content-Length: 0\r\n\
         Connection: close\r\n\r\n";
    let _ = stream.write_all(resp.as_bytes());
    let _ = stream.flush();
}

pub fn send_status(stream: &mut TcpStream, status: u16) {
    send_bytes(stream, status, "text/plain; charset=utf-8", b"");
}

pub fn send_json<T: Serialize>(stream: &mut TcpStream, status: u16, value: &T) {
    let body = serde_json::to_vec(value).unwrap_or_else(|_| b"{}".to_vec());
    send_bytes(stream, status, "application/json; charset=utf-8", &body);
}

pub fn send_bytes(stream: &mut TcpStream, status: u16, content_type: &str, body: &[u8]) {
    let hdr = format!(
        "HTTP/1.1 {status} {}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type, Authorization, X-Filename, X-Asset-Path\r\n\
         Connection: close\r\n\r\n",
        status_reason(status),
        body.len()
    );
    let _ = stream.write_all(hdr.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

pub fn serve_static_or_spa(stream: &mut TcpStream, path: &str) {
    if let Some((bytes, mime)) = embedded_static::lookup(path) {
        send_bytes(stream, 200, mime, bytes);
        return;
    }
    if !path.starts_with("/api/") && !path.starts_with("/ws/") {
        if let Some((bytes, mime)) = embedded_static::lookup("/index.html") {
            send_bytes(stream, 200, mime, bytes);
            return;
        }
        let placeholder = r#"<!doctype html>
<html lang="en">
<head><meta charset="utf-8"><title>RoboStudio Backend</title>
<style>body{font-family:system-ui,sans-serif;background:#0f1419;color:#e6edf3;padding:2.5rem;line-height:1.6}code{background:#1b2430;padding:2px 6px;border-radius:4px}</style>
</head>
<body>
<h1>RoboStudio Rust Backend Online</h1>
<p>Static bundle <code>studio-web/dist/</code> is not yet built. Start Vite dev server on <code>http://127.0.0.1:5174</code> or run <code>cd studio-web &amp;&amp; npm run build</code> then rebuild <code>robostudio</code>.</p>
<ul>
<li>Binary WebSocket stream: <code>ws://127.0.0.1:9000/ws/bin</code> (protocol <code>RSB1</code>)</li>
<li>Health check: <a href="/api/health" style="color:#58a6ff">/api/health</a></li>
<li>Data sources: <a href="/api/sources" style="color:#58a6ff">/api/sources</a></li>
<li>MCAP recordings: <a href="/api/mcap/list" style="color:#58a6ff">/api/mcap/list</a></li>
</ul>
</body></html>"#;
        send_bytes(
            stream,
            200,
            "text/html; charset=utf-8",
            placeholder.as_bytes(),
        );
        return;
    }
    send_json(
        stream,
        404,
        &serde_json::json!({ "ok": false, "error": "not found" }),
    );
}

pub fn percent_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        } else if bytes[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

pub fn extract_query_param(query: &str, key: &str) -> Option<String> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key && !v.is_empty() {
                return Some(percent_decode(v));
            }
        }
    }
    None
}

pub fn decode_hex_bytes(raw: &str) -> Result<Vec<u8>, String> {
    let filtered: String = raw
        .chars()
        .filter(|c| !c.is_whitespace() && *c != ':' && *c != '-')
        .collect();
    let hex = filtered.strip_prefix("0x").unwrap_or(&filtered);
    if hex.len() % 2 != 0 {
        return Err("cdr_hex must contain an even number of hex digits".to_string());
    }
    let mut out = Vec::with_capacity(hex.len() / 2);
    for pair in hex.as_bytes().chunks_exact(2) {
        let s = std::str::from_utf8(pair).map_err(|_| "non-ASCII hex input".to_string())?;
        let b = u8::from_str_radix(s, 16).map_err(|_| format!("invalid hex byte '{s}'"))?;
        out.push(b);
    }
    Ok(out)
}

pub fn encode_hex_bytes(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

pub fn sanitize_slug(raw: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else if ch.is_whitespace() || ch == '.' {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches('_').trim_matches('-');
    if trimmed.is_empty() {
        fallback.to_string()
    } else {
        trimmed.chars().take(64).collect()
    }
}

pub fn is_safe_single_filename(name: &str) -> bool {
    !name.is_empty()
        && !name.contains('/')
        && !name.contains('\\')
        && !name.contains("..")
        && !name.starts_with('.')
        && name.len() <= 128
}

pub fn now_epoch_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

pub fn urdf_asset_mime(path: &str) -> &'static str {
    let lower = path.to_ascii_lowercase();
    if lower.ends_with(".stl") {
        "model/stl"
    } else if lower.ends_with(".glb") {
        "model/gltf-binary"
    } else if lower.ends_with(".gltf") {
        "model/gltf+json"
    } else if lower.ends_with(".dae") {
        "model/vnd.collada+xml"
    } else if lower.ends_with(".obj") || lower.ends_with(".urdf") || lower.ends_with(".xacro") {
        "text/plain; charset=utf-8"
    } else {
        "application/octet-stream"
    }
}
