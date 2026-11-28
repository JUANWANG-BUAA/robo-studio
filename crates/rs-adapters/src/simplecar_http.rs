//! Pure-std HTTP/1.1 client for proxying `GET` / `POST` requests to `simplecar-rs`.

use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::Duration;

#[derive(Debug, Clone)]
pub struct HttpProxyResponse {
    pub status_code: u16,
    pub content_type: String,
    pub body: Vec<u8>,
}

/// Parses an `http://host:port[/prefix]` URL into `(host_port, base_path)`.
pub fn parse_http_base(url: &str) -> Result<(String, String), String> {
    let trimmed = url.trim();
    let rest = trimmed
        .strip_prefix("http://")
        .ok_or_else(|| format!("unsupported scheme (expected http://): {trimmed}"))?;
    if let Some((host_port, path)) = rest.split_once('/') {
        let base_path = format!("/{}", path.trim_end_matches('/'));
        Ok((host_port.to_string(), base_path))
    } else {
        Ok((rest.to_string(), String::new()))
    }
}

/// Executes a synchronous HTTP/1.1 request against `base_url + path`.
pub fn proxy_request(
    base_url: &str,
    method: &str,
    path: &str,
    body: Option<&[u8]>,
    timeout: Duration,
) -> Result<HttpProxyResponse, String> {
    let (host_port, base_path) = parse_http_base(base_url)?;
    let normalized_path = if path.starts_with('/') {
        format!("{base_path}{path}")
    } else {
        format!("{base_path}/{path}")
    };

    let mut stream = TcpStream::connect(&host_port)
        .map_err(|e| format!("failed to connect to {host_port}: {e}"))?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));

    let payload = body.unwrap_or(&[]);
    let req = if payload.is_empty() && method.eq_ignore_ascii_case("GET") {
        format!(
            "{method} {normalized_path} HTTP/1.1\r\n\
             Host: {host_port}\r\n\
             Accept: application/json\r\n\
             Connection: close\r\n\r\n"
        )
    } else {
        format!(
            "{method} {normalized_path} HTTP/1.1\r\n\
             Host: {host_port}\r\n\
             Content-Type: application/json\r\n\
             Content-Length: {}\r\n\
             Accept: application/json\r\n\
             Connection: close\r\n\r\n",
            payload.len()
        )
    };

    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("failed to write HTTP request: {e}"))?;
    if !payload.is_empty() {
        stream
            .write_all(payload)
            .map_err(|e| format!("failed to write HTTP body: {e}"))?;
    }
    let _ = stream.flush();

    let mut raw = Vec::with_capacity(4096);
    let mut buf = [0u8; 4096];
    loop {
        match stream.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => raw.extend_from_slice(&buf[..n]),
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                if !raw.is_empty() {
                    break;
                }
                return Err(format!("HTTP proxy read timeout from {host_port}"));
            }
            Err(e) => return Err(format!("HTTP proxy read error: {e}")),
        }
    }

    let Some(header_end) = raw.windows(4).position(|w| w == b"\r\n\r\n") else {
        return Err("malformed HTTP response (missing header terminator)".to_string());
    };
    let header_str = String::from_utf8_lossy(&raw[..header_end]);
    let mut lines = header_str.split("\r\n");
    let status_line = lines.next().unwrap_or("HTTP/1.1 502 Bad Gateway");
    let status_code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(502);

    let mut content_type = "application/json; charset=utf-8".to_string();
    let mut is_chunked = false;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("content-type") {
                content_type = v.trim().to_string();
            } else if k.trim().eq_ignore_ascii_case("transfer-encoding")
                && v.to_ascii_lowercase().contains("chunked")
            {
                is_chunked = true;
            }
        }
    }

    let raw_body = &raw[header_end + 4..];
    let body_bytes = if is_chunked {
        decode_chunked(raw_body)
    } else {
        raw_body.to_vec()
    };

    Ok(HttpProxyResponse {
        status_code,
        content_type,
        body: body_bytes,
    })
}

fn decode_chunked(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    while pos < input.len() {
        let Some(rel_end) = input[pos..].windows(2).position(|w| w == b"\r\n") else {
            break;
        };
        let size_line = String::from_utf8_lossy(&input[pos..pos + rel_end]);
        let size_hex = size_line.split(';').next().unwrap_or("").trim();
        let Ok(chunk_len) = usize::from_str_radix(size_hex, 16) else {
            break;
        };
        pos += rel_end + 2;
        if chunk_len == 0 || pos + chunk_len > input.len() {
            break;
        }
        out.extend_from_slice(&input[pos..pos + chunk_len]);
        pos += chunk_len;
        if input.get(pos..pos + 2) == Some(b"\r\n") {
            pos += 2;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_http_base_and_decodes_chunked() {
        let (hp, bp) = parse_http_base("http://127.0.0.1:8000").unwrap();
        assert_eq!(hp, "127.0.0.1:8000");
        assert_eq!(bp, "");

        let (hp2, bp2) = parse_http_base("http://localhost:8000/v1/").unwrap();
        assert_eq!(hp2, "localhost:8000");
        assert_eq!(bp2, "/v1");

        let chunked = b"5\r\nhello\r\n6\r\n world\r\n0\r\n\r\n";
        assert_eq!(decode_chunked(chunked), b"hello world");
    }
}
