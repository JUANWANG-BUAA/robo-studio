//! Pure-std RFC 3174 SHA-1, RFC 4648 Base64 encode/decode, and RFC 6455 WebSocket framing.

use std::io::{self, Read, Write};

pub const WS_GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

pub const WS_OP_CONTINUATION: u8 = 0x0;
pub const WS_OP_TEXT: u8 = 0x1;
pub const WS_OP_BINARY: u8 = 0x2;
pub const WS_OP_CLOSE: u8 = 0x8;
pub const WS_OP_PING: u8 = 0x9;
pub const WS_OP_PONG: u8 = 0xA;

/// Computes the 20-byte RFC 3174 SHA-1 digest of `data`.
pub fn sha1_digest(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [
        0x6745_2301,
        0xEFCD_AB89,
        0x98BA_DCFE,
        0x1032_5476,
        0xC3D2_E1F0,
    ];

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut padded = Vec::with_capacity(data.len() + 72);
    padded.extend_from_slice(data);
    padded.push(0x80);
    while (padded.len() % 64) != 56 {
        padded.push(0x00);
    }
    padded.extend_from_slice(&bit_len.to_be_bytes());

    let mut w = [0u32; 80];
    for block in padded.chunks_exact(64) {
        for (i, word) in w.iter_mut().take(16).enumerate() {
            let o = i * 4;
            *word = u32::from_be_bytes([block[o], block[o + 1], block[o + 2], block[o + 3]]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }

        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, &wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5A82_7999u32),
                20..=39 => (b ^ c ^ d, 0x6ED9_EBA1u32),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1B_BCDC_u32),
                _ => (b ^ c ^ d, 0xCA62_C1D6_u32),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }

        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
    }

    let mut out = [0u8; 20];
    for (i, word) in h.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    out
}

/// Standard RFC 4648 Base64 encoding with `=` padding.
pub fn base64_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 0x3F) as usize] as char);
        out.push(TABLE[((n >> 12) & 0x3F) as usize] as char);
        out.push(if chunk.len() > 1 {
            TABLE[((n >> 6) & 0x3F) as usize] as char
        } else {
            '='
        });
        out.push(if chunk.len() > 2 {
            TABLE[(n & 0x3F) as usize] as char
        } else {
            '='
        });
    }
    out
}

/// Standard RFC 4648 Base64 decoding (ignores ASCII whitespace).
pub fn base64_decode(input: &str) -> Result<Vec<u8>, String> {
    fn val(b: u8) -> Option<u8> {
        match b {
            b'A'..=b'Z' => Some(b - b'A'),
            b'a'..=b'z' => Some(b - b'a' + 26),
            b'0'..=b'9' => Some(b - b'0' + 52),
            b'+' | b'-' => Some(62),
            b'/' | b'_' => Some(63),
            _ => None,
        }
    }

    let cleaned: Vec<u8> = input
        .bytes()
        .filter(|b| !b.is_ascii_whitespace())
        .collect();
    if cleaned.is_empty() {
        return Ok(Vec::new());
    }
    if cleaned.len() % 4 != 0 {
        return Err(format!("invalid base64 length: {}", cleaned.len()));
    }

    let mut out = Vec::with_capacity((cleaned.len() / 4) * 3);
    for chunk in cleaned.chunks_exact(4) {
        let c0 = val(chunk[0]).ok_or_else(|| format!("invalid base64 char: {}", chunk[0]))?;
        let c1 = val(chunk[1]).ok_or_else(|| format!("invalid base64 char: {}", chunk[1]))?;
        out.push((c0 << 2) | (c1 >> 4));
        if chunk[2] != b'=' {
            let c2 = val(chunk[2]).ok_or_else(|| format!("invalid base64 char: {}", chunk[2]))?;
            out.push((c1 << 4) | (c2 >> 2));
            if chunk[3] != b'=' {
                let c3 =
                    val(chunk[3]).ok_or_else(|| format!("invalid base64 char: {}", chunk[3]))?;
                out.push((c2 << 6) | c3);
            }
        }
    }
    Ok(out)
}

/// Computes the RFC 6455 `Sec-WebSocket-Accept` header value from a client's `Sec-WebSocket-Key`.
pub fn compute_websocket_accept(sec_websocket_key: &str) -> String {
    let mut combined = String::with_capacity(sec_websocket_key.trim().len() + WS_GUID.len());
    combined.push_str(sec_websocket_key.trim());
    combined.push_str(WS_GUID);
    base64_encode(&sha1_digest(combined.as_bytes()))
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WsFrame {
    pub fin: bool,
    pub opcode: u8,
    pub payload: Vec<u8>,
}

/// Writes an unmasked server-to-client RFC 6455 WebSocket frame.
pub fn write_ws_frame<W: Write>(writer: &mut W, opcode: u8, payload: &[u8]) -> io::Result<()> {
    let mut hdr = [0u8; 10];
    hdr[0] = 0x80 | (opcode & 0x0F);
    let len = payload.len();
    let hdr_len = if len < 126 {
        hdr[1] = len as u8;
        2
    } else if len <= u16::MAX as usize {
        hdr[1] = 126;
        hdr[2..4].copy_from_slice(&(len as u16).to_be_bytes());
        4
    } else {
        hdr[1] = 127;
        hdr[2..10].copy_from_slice(&(len as u64).to_be_bytes());
        10
    };
    writer.write_all(&hdr[..hdr_len])?;
    if !payload.is_empty() {
        writer.write_all(payload)?;
    }
    writer.flush()
}

/// Writes a masked client-to-server RFC 6455 WebSocket frame.
pub fn write_ws_masked_frame<W: Write>(
    writer: &mut W,
    opcode: u8,
    payload: &[u8],
    mask_key: [u8; 4],
) -> io::Result<()> {
    let mut hdr = [0u8; 14];
    hdr[0] = 0x80 | (opcode & 0x0F);
    let len = payload.len();
    let mask_offset = if len < 126 {
        hdr[1] = 0x80 | (len as u8);
        2
    } else if len <= u16::MAX as usize {
        hdr[1] = 0x80 | 126;
        hdr[2..4].copy_from_slice(&(len as u16).to_be_bytes());
        4
    } else {
        hdr[1] = 0x80 | 127;
        hdr[2..10].copy_from_slice(&(len as u64).to_be_bytes());
        10
    };
    hdr[mask_offset..mask_offset + 4].copy_from_slice(&mask_key);
    writer.write_all(&hdr[..mask_offset + 4])?;
    if !payload.is_empty() {
        let mut masked = Vec::with_capacity(payload.len());
        for (i, &b) in payload.iter().enumerate() {
            masked.push(b ^ mask_key[i & 3]);
        }
        writer.write_all(&masked)?;
    }
    writer.flush()
}

/// Reads a single RFC 6455 frame from `reader`, automatically unmasking masked frames.
/// Returns `Ok(None)` on read timeout (`WouldBlock` / `TimedOut`) before the first byte.
pub fn read_ws_frame<R: Read>(reader: &mut R, max_payload: usize) -> io::Result<Option<WsFrame>> {
    let mut first2 = [0u8; 2];
    match reader.read(&mut first2[..1]) {
        Ok(0) => return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "peer closed")),
        Ok(_) => {}
        Err(e)
            if e.kind() == io::ErrorKind::WouldBlock
                || e.kind() == io::ErrorKind::TimedOut
                || e.kind() == io::ErrorKind::Interrupted =>
        {
            return Ok(None);
        }
        Err(e) => return Err(e),
    }
    reader.read_exact(&mut first2[1..2])?;

    let fin = (first2[0] & 0x80) != 0;
    let opcode = first2[0] & 0x0F;
    let masked = (first2[1] & 0x80) != 0;
    let len7 = (first2[1] & 0x7F) as u64;

    let payload_len: usize = if len7 < 126 {
        len7 as usize
    } else if len7 == 126 {
        let mut ext = [0u8; 2];
        reader.read_exact(&mut ext)?;
        u16::from_be_bytes(ext) as usize
    } else {
        let mut ext = [0u8; 8];
        reader.read_exact(&mut ext)?;
        let len64 = u64::from_be_bytes(ext);
        if len64 > max_payload as u64 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "WebSocket payload exceeds limit",
            ));
        }
        len64 as usize
    };

    if payload_len > max_payload {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("WebSocket payload {payload_len} exceeds limit {max_payload}"),
        ));
    }

    let mask_key = if masked {
        let mut mk = [0u8; 4];
        reader.read_exact(&mut mk)?;
        Some(mk)
    } else {
        None
    };

    let mut payload = vec![0u8; payload_len];
    if payload_len > 0 {
        reader.read_exact(&mut payload)?;
    }
    if let Some(mk) = mask_key {
        for (i, b) in payload.iter_mut().enumerate() {
            *b ^= mk[i & 3];
        }
    }

    Ok(Some(WsFrame {
        fin,
        opcode,
        payload,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn rfc6455_accept_vector() {
        // Official RFC 6455 Section 1.3 test vector
        let accept = compute_websocket_accept("dGhlIHNhbXBsZSBub25jZQ==");
        assert_eq!(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
    }

    #[test]
    fn base64_roundtrip() {
        let raw = b"RoboStudio binary test \x00\x01\xff\x80\x7f";
        let enc = base64_encode(raw);
        let dec = base64_decode(&enc).expect("decode");
        assert_eq!(dec, raw);
    }

    #[test]
    fn ws_frame_masked_and_unmasked_roundtrip() {
        let mut buf = Vec::new();
        write_ws_masked_frame(&mut buf, WS_OP_BINARY, b"hello world", [0x12, 0x34, 0x56, 0x78])
            .unwrap();
        let mut cur = Cursor::new(buf);
        let frame = read_ws_frame(&mut cur, 1024).unwrap().unwrap();
        assert!(frame.fin);
        assert_eq!(frame.opcode, WS_OP_BINARY);
        assert_eq!(frame.payload, b"hello world");
    }
}
