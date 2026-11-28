//! Pure-std parsers & discovery for real open-source robotics datasets.
//!
//! Supports:
//! - **PCD v0.7** (`DATA ascii`, `DATA binary` AoS, and `DATA binary_compressed` LZF + SoA)
//! - **PLY** (`ascii` and `binary_little_endian` vertex clouds)
//! - **KITTI Velodyne `.bin`** (packed LE `f32[4]`)
//! - **KITTI 3×4 Camera-Frame Trajectory `.txt`** (converted to ROS Z-up)
//! - **TUM RGB-D Trajectory `.txt`** (`timestamp tx ty tz qx qy qz qw`)
//! - **Closed-form Horn (1987) SE(3) rigid trajectory alignment** (zero external deps)
//! - **Recursive open-dataset discovery** with automatic GT trajectory pairing

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::mcap_reader::McapRecording;
use crate::rosbag1::Ros1Bag;
use crate::tf::{euler_zyx_to_quat, quat_normalize, quat_to_euler_zyx, rotate_vec3};
use crate::wire::GaussianSplat;

const MAX_LZF_OUTPUT_BYTES: usize = 256 * 1024 * 1024;
const MAX_POINTS_CAP: usize = 10_000_000;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParsedPointCloud {
    pub points: Vec<[f32; 4]>,
    pub total_points: usize,
    pub valid_points: usize,
    pub nan_filtered: usize,
    pub min_xyz: [f32; 3],
    pub max_xyz: [f32; 3],
    pub format: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TrajectoryPose {
    pub ts_ns: u64,
    pub pos: [f64; 3],
    pub quat_xyzw: [f64; 4],
    pub yaw_rad: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OpenDatasetSummary {
    pub id: String,
    pub name: String,
    pub format: String,
    /// `"pointcloud"` | `"trajectory"` | `"mcap"`
    pub category: String,
    pub path: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gt_path: Option<String>,
    pub size_bytes: u64,
    pub summary_text: String,
    pub points_or_frames: usize,
}

/// Pure-Rust LZF decompressor matching PCL's `pcl::lzfDecompress` / LibLZF format.
///
/// Validates all input and output bounds; never panics on truncated or malicious streams.
pub fn lzf_decompress(input: &[u8], expected_len: usize) -> Result<Vec<u8>, String> {
    if expected_len > MAX_LZF_OUTPUT_BYTES {
        return Err(format!(
            "LZF uncompressed size {expected_len} exceeds safety limit {MAX_LZF_OUTPUT_BYTES}"
        ));
    }
    let mut out = Vec::with_capacity(expected_len);
    let mut i = 0usize;
    let n = input.len();

    while i < n {
        let ctrl = input[i] as usize;
        i += 1;

        if ctrl < 32 {
            // Literal run of (ctrl + 1) bytes
            let count = ctrl + 1;
            if i + count > n {
                return Err(format!(
                    "LZF literal run truncated at input offset {i} (need {count}, remain {})",
                    n.saturating_sub(i)
                ));
            }
            if out.len() + count > expected_len {
                return Err(format!(
                    "LZF output overflow during literal run ({} + {count} > {expected_len})",
                    out.len()
                ));
            }
            out.extend_from_slice(&input[i..i + count]);
            i += count;
        } else {
            // Back-reference
            let mut len = ctrl >> 5;
            let mut ref_offset = (ctrl & 0x1F) << 8;

            if len == 7 {
                if i >= n {
                    return Err("LZF truncated extended match length byte".to_string());
                }
                len += input[i] as usize;
                i += 1;
            }
            if i >= n {
                return Err("LZF truncated back-reference low offset byte".to_string());
            }
            ref_offset += input[i] as usize + 1;
            i += 1;
            len += 2;

            if ref_offset == 0 || ref_offset > out.len() {
                return Err(format!(
                    "LZF invalid back-reference offset {ref_offset} at output len {}",
                    out.len()
                ));
            }
            if out.len() + len > expected_len {
                return Err(format!(
                    "LZF output overflow during match ({} + {len} > {expected_len})",
                    out.len()
                ));
            }
            // Byte-by-byte copy (handles overlapping RLE back-references accurately)
            for _ in 0..len {
                let b = out[out.len() - ref_offset];
                out.push(b);
            }
        }
    }

    if out.len() != expected_len {
        return Err(format!(
            "LZF decompressed length mismatch: expected {expected_len}, got {}",
            out.len()
        ));
    }
    Ok(out)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PcdFieldType {
    Float,
    Signed,
    Unsigned,
}

#[derive(Debug, Clone)]
struct PcdHeader {
    fields: Vec<String>,
    sizes: Vec<usize>,
    types: Vec<PcdFieldType>,
    counts: Vec<usize>,
    points: usize,
    data_mode: String,
    data_offset: usize,
}

fn parse_pcd_header(bytes: &[u8]) -> Result<PcdHeader, String> {
    if bytes.is_empty() {
        return Err("empty PCD buffer".to_string());
    }
    let mut fields: Vec<String> = Vec::new();
    let mut sizes: Vec<usize> = Vec::new();
    let mut types: Vec<PcdFieldType> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut width: Option<usize> = None;
    let mut height: Option<usize> = None;
    let mut points: Option<usize> = None;

    let mut pos = 0usize;
    let mut data_mode: Option<String> = None;
    let mut data_offset = 0usize;

    while pos < bytes.len() {
        let line_end = bytes[pos..]
            .iter()
            .position(|&b| b == b'\n')
            .map(|p| pos + p)
            .unwrap_or(bytes.len());
        let line_raw = &bytes[pos..line_end];
        let next_pos = if line_end < bytes.len() {
            line_end + 1
        } else {
            bytes.len()
        };

        let line = std::str::from_utf8(line_raw)
            .map_err(|e| format!("invalid UTF-8 in PCD header: {e}"))?
            .trim();
        pos = next_pos;

        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(key) = parts.next() else {
            continue;
        };
        match key.to_ascii_uppercase().as_str() {
            "VERSION" | "VIEWPOINT" => {}
            "FIELDS" => {
                fields = parts.map(|s| s.to_ascii_lowercase()).collect();
            }
            "SIZE" => {
                sizes = parts
                    .map(|s| s.parse::<usize>().map_err(|e| format!("invalid PCD SIZE '{s}': {e}")))
                    .collect::<Result<Vec<_>, _>>()?;
            }
            "TYPE" => {
                types = parts
                    .map(|s| match s.to_ascii_uppercase().as_str() {
                        "F" => Ok(PcdFieldType::Float),
                        "I" => Ok(PcdFieldType::Signed),
                        "U" => Ok(PcdFieldType::Unsigned),
                        other => Err(format!("unsupported PCD TYPE '{other}'")),
                    })
                    .collect::<Result<Vec<_>, _>>()?;
            }
            "COUNT" => {
                counts = parts
                    .map(|s| s.parse::<usize>().map_err(|e| format!("invalid PCD COUNT '{s}': {e}")))
                    .collect::<Result<Vec<_>, _>>()?;
            }
            "WIDTH" => {
                if let Some(v) = parts.next() {
                    width = Some(v.parse::<usize>().map_err(|e| format!("invalid PCD WIDTH: {e}"))?);
                }
            }
            "HEIGHT" => {
                if let Some(v) = parts.next() {
                    height = Some(v.parse::<usize>().map_err(|e| format!("invalid PCD HEIGHT: {e}"))?);
                }
            }
            "POINTS" => {
                if let Some(v) = parts.next() {
                    points = Some(v.parse::<usize>().map_err(|e| format!("invalid PCD POINTS: {e}"))?);
                }
            }
            "DATA" => {
                let mode = parts
                    .next()
                    .ok_or_else(|| "missing mode after PCD DATA".to_string())?
                    .to_ascii_lowercase();
                data_mode = Some(mode);
                data_offset = pos;
                break;
            }
            _ => {}
        }
        if pos > 64 * 1024 {
            return Err("PCD header exceeded 64KB without DATA directive".to_string());
        }
    }

    let data_mode = data_mode.ok_or_else(|| "missing DATA directive in PCD header".to_string())?;
    if fields.is_empty() || fields.len() != sizes.len() || fields.len() != types.len() {
        return Err("PCD header FIELDS/SIZE/TYPE missing or length mismatch".to_string());
    }
    if counts.is_empty() {
        counts = vec![1; fields.len()];
    } else if counts.len() != fields.len() {
        return Err("PCD header COUNT length mismatch".to_string());
    }
    for (&sz, &tp) in sizes.iter().zip(types.iter()) {
        match (tp, sz) {
            (PcdFieldType::Float, 4 | 8)
            | (PcdFieldType::Signed, 1 | 2 | 4)
            | (PcdFieldType::Unsigned, 1 | 2 | 4) => {}
            _ => return Err(format!("unsupported PCD field type/size combo: {tp:?}/{sz}")),
        }
    }

    let total_points = match (points, width, height) {
        (Some(p), _, _) => p,
        (None, Some(w), Some(h)) => w.checked_mul(h).ok_or("PCD WIDTH*HEIGHT overflow")?,
        (None, Some(w), None) => w,
        _ => return Err("missing POINTS/WIDTH in PCD header".to_string()),
    };
    if total_points == 0 || total_points > MAX_POINTS_CAP {
        return Err(format!("invalid PCD point count: {total_points}"));
    }

    Ok(PcdHeader {
        fields,
        sizes,
        types,
        counts,
        points: total_points,
        data_mode,
        data_offset,
    })
}

#[inline]
fn read_scalar_le(buf: &[u8], offset: usize, ftype: PcdFieldType, size: usize) -> Result<f32, String> {
    if offset + size > buf.len() {
        return Err(format!(
            "binary scalar out of bounds at {offset} (size {size}, len {})",
            buf.len()
        ));
    }
    let s = &buf[offset..offset + size];
    Ok(match (ftype, size) {
        (PcdFieldType::Float, 4) => f32::from_le_bytes([s[0], s[1], s[2], s[3]]),
        (PcdFieldType::Float, 8) => {
            f64::from_le_bytes([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]) as f32
        }
        (PcdFieldType::Signed, 1) => (s[0] as i8) as f32,
        (PcdFieldType::Signed, 2) => i16::from_le_bytes([s[0], s[1]]) as f32,
        (PcdFieldType::Signed, 4) => i32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f32,
        (PcdFieldType::Unsigned, 1) => s[0] as f32,
        (PcdFieldType::Unsigned, 2) => u16::from_le_bytes([s[0], s[1]]) as f32,
        (PcdFieldType::Unsigned, 4) => u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f32,
        _ => return Err(format!("unsupported scalar {ftype:?}/{size}")),
    })
}

fn finalize_point_cloud(
    mut raw_pts: Vec<[f32; 4]>,
    total_points: usize,
    has_intensity: bool,
    format: String,
) -> Result<ParsedPointCloud, String> {
    let mut points = Vec::with_capacity(raw_pts.len());
    let mut nan_filtered = 0usize;
    let mut min_xyz = [f32::INFINITY; 3];
    let mut max_xyz = [f32::NEG_INFINITY; 3];
    let mut max_intensity = 0.0f32;

    for p in raw_pts.drain(..) {
        if !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()) {
            nan_filtered += 1;
            continue;
        }
        for k in 0..3 {
            if p[k] < min_xyz[k] {
                min_xyz[k] = p[k];
            }
            if p[k] > max_xyz[k] {
                max_xyz[k] = p[k];
            }
        }
        let inten = if has_intensity && p[3].is_finite() && p[3] >= 0.0 {
            if p[3] > max_intensity {
                max_intensity = p[3];
            }
            p[3]
        } else {
            0.65
        };
        points.push([p[0], p[1], p[2], inten]);
    }

    if points.is_empty() {
        return Err("point cloud contains 0 valid finite points".to_string());
    }

    // Normalize intensity to 0..=1 if raw intensity exceeded 1.0 (e.g. 0..255 LMS400 reflectance)
    if has_intensity && max_intensity > 1.0 {
        let inv = 1.0 / max_intensity;
        for p in &mut points {
            p[3] = (p[3] * inv).clamp(0.0, 1.0);
        }
    } else {
        for p in &mut points {
            p[3] = p[3].clamp(0.0, 1.0);
        }
    }

    let valid_points = points.len();
    Ok(ParsedPointCloud {
        points,
        total_points: total_points.max(valid_points + nan_filtered),
        valid_points,
        nan_filtered,
        min_xyz,
        max_xyz,
        format,
    })
}

/// Parses a PCD v0.7 point cloud from raw bytes (`ascii`, `binary`, or `binary_compressed`).
pub fn parse_pcd_bytes(bytes: &[u8]) -> Result<ParsedPointCloud, String> {
    let hdr = parse_pcd_header(bytes)?;
    let x_idx = hdr
        .fields
        .iter()
        .position(|f| f == "x")
        .ok_or_else(|| "PCD missing 'x' field".to_string())?;
    let y_idx = hdr
        .fields
        .iter()
        .position(|f| f == "y")
        .ok_or_else(|| "PCD missing 'y' field".to_string())?;
    let z_idx = hdr
        .fields
        .iter()
        .position(|f| f == "z")
        .ok_or_else(|| "PCD missing 'z' field".to_string())?;
    let i_idx = hdr
        .fields
        .iter()
        .position(|f| f == "intensity" || f == "reflectance" || f == "i");

    let payload = &bytes[hdr.data_offset..];
    let n = hdr.points;

    // Precompute byte offsets & scalar token offsets per field
    let mut field_byte_sizes = Vec::with_capacity(hdr.fields.len());
    let mut field_aos_offsets = Vec::with_capacity(hdr.fields.len());
    let mut field_tok_offsets = Vec::with_capacity(hdr.fields.len());
    let mut stride = 0usize;
    let mut tok_stride = 0usize;
    for f in 0..hdr.fields.len() {
        let fbytes = hdr.sizes[f]
            .checked_mul(hdr.counts[f])
            .ok_or("PCD field size overflow")?;
        field_aos_offsets.push(stride);
        field_byte_sizes.push(fbytes);
        field_tok_offsets.push(tok_stride);
        stride = stride.checked_add(fbytes).ok_or("PCD point stride overflow")?;
        tok_stride = tok_stride
            .checked_add(hdr.counts[f])
            .ok_or("PCD token stride overflow")?;
    }

    let mut raw_pts = Vec::with_capacity(n);

    match hdr.data_mode.as_str() {
        "ascii" => {
            let text = std::str::from_utf8(payload)
                .map_err(|e| format!("invalid UTF-8 in PCD ascii body: {e}"))?;
            let tx = field_tok_offsets[x_idx];
            let ty = field_tok_offsets[y_idx];
            let tz = field_tok_offsets[z_idx];
            let ti = i_idx.map(|idx| field_tok_offsets[idx]);

            for line in text.lines() {
                let l = line.trim();
                if l.is_empty() || l.starts_with('#') {
                    continue;
                }
                let toks: Vec<&str> = l.split_whitespace().collect();
                if toks.len() < tok_stride {
                    return Err(format!(
                        "PCD ascii line has {} columns, expected at least {tok_stride}",
                        toks.len()
                    ));
                }
                let x = parse_ascii_f32(toks[tx])?;
                let y = parse_ascii_f32(toks[ty])?;
                let z = parse_ascii_f32(toks[tz])?;
                let inten = match ti {
                    Some(idx) => parse_ascii_f32(toks[idx]).unwrap_or(0.65),
                    None => 0.65,
                };
                raw_pts.push([x, y, z, inten]);
            }
            if raw_pts.is_empty() {
                return Err("PCD ascii body contained no points".to_string());
            }
            let total = n.max(raw_pts.len());
            finalize_point_cloud(raw_pts, total, i_idx.is_some(), "pcd_ascii".to_string())
        }
        "binary" => {
            let needed = n.checked_mul(stride).ok_or("PCD binary payload size overflow")?;
            if payload.len() < needed {
                return Err(format!(
                    "PCD binary payload truncated: need {needed} bytes for {n} points, got {}",
                    payload.len()
                ));
            }
            let ox = field_aos_offsets[x_idx];
            let oy = field_aos_offsets[y_idx];
            let oz = field_aos_offsets[z_idx];
            let oi = i_idx.map(|idx| field_aos_offsets[idx]);

            for p in 0..n {
                let base = p * stride;
                let x = read_scalar_le(payload, base + ox, hdr.types[x_idx], hdr.sizes[x_idx])?;
                let y = read_scalar_le(payload, base + oy, hdr.types[y_idx], hdr.sizes[y_idx])?;
                let z = read_scalar_le(payload, base + oz, hdr.types[z_idx], hdr.sizes[z_idx])?;
                let inten = match (i_idx, oi) {
                    (Some(idx), Some(off)) => {
                        read_scalar_le(payload, base + off, hdr.types[idx], hdr.sizes[idx])?
                    }
                    _ => 0.65,
                };
                raw_pts.push([x, y, z, inten]);
            }
            finalize_point_cloud(raw_pts, n, i_idx.is_some(), "pcd_binary".to_string())
        }
        "binary_compressed" => {
            if payload.len() < 8 {
                return Err("PCD binary_compressed payload too short for size header".to_string());
            }
            let compressed_size =
                u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) as usize;
            let uncompressed_size =
                u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]) as usize;
            if 8 + compressed_size > payload.len() {
                return Err(format!(
                    "PCD binary_compressed truncated: header claims {compressed_size} bytes, got {}",
                    payload.len() - 8
                ));
            }
            let expected_min = n.checked_mul(stride).ok_or("PCD SoA size overflow")?;
            if uncompressed_size < expected_min {
                return Err(format!(
                    "PCD binary_compressed uncompressed_size ({uncompressed_size}) < POINTS*stride ({expected_min})"
                ));
            }
            let decompressed = lzf_decompress(&payload[8..8 + compressed_size], uncompressed_size)?;

            // PCL binary_compressed uses Structure-of-Arrays (SoA) planar layout:
            // All `n` values of field 0 contiguous, then all `n` values of field 1, etc.
            let mut field_soa_starts = Vec::with_capacity(hdr.fields.len());
            let mut soa_cursor = 0usize;
            for &fbytes in &field_byte_sizes {
                field_soa_starts.push(soa_cursor);
                let col_bytes = n.checked_mul(fbytes).ok_or("PCD SoA column overflow")?;
                soa_cursor = soa_cursor
                    .checked_add(col_bytes)
                    .ok_or("PCD SoA offset overflow")?;
            }
            if soa_cursor > decompressed.len() {
                return Err("PCD SoA columns exceed decompressed buffer".to_string());
            }

            let sx = field_soa_starts[x_idx];
            let sy = field_soa_starts[y_idx];
            let sz = field_soa_starts[z_idx];
            let si = i_idx.map(|idx| field_soa_starts[idx]);

            let bx = field_byte_sizes[x_idx];
            let by = field_byte_sizes[y_idx];
            let bz = field_byte_sizes[z_idx];
            let bi = i_idx.map(|idx| field_byte_sizes[idx]);

            for p in 0..n {
                let x = read_scalar_le(&decompressed, sx + p * bx, hdr.types[x_idx], hdr.sizes[x_idx])?;
                let y = read_scalar_le(&decompressed, sy + p * by, hdr.types[y_idx], hdr.sizes[y_idx])?;
                let z = read_scalar_le(&decompressed, sz + p * bz, hdr.types[z_idx], hdr.sizes[z_idx])?;
                let inten = match (i_idx, si, bi) {
                    (Some(idx), Some(s_off), Some(b_sz)) => {
                        read_scalar_le(&decompressed, s_off + p * b_sz, hdr.types[idx], hdr.sizes[idx])?
                    }
                    _ => 0.65,
                };
                raw_pts.push([x, y, z, inten]);
            }
            finalize_point_cloud(
                raw_pts,
                n,
                i_idx.is_some(),
                "pcd_binary_compressed".to_string(),
            )
        }
        other => Err(format!("unsupported PCD DATA mode: '{other}'")),
    }
}

fn parse_ascii_f32(tok: &str) -> Result<f32, String> {
    if tok.eq_ignore_ascii_case("nan") {
        return Ok(f32::NAN);
    }
    tok.parse::<f32>()
        .map_err(|e| format!("invalid float token '{tok}': {e}"))
}

/// Parses a PLY (`ascii` or `binary_little_endian`) vertex point cloud from raw bytes.
pub fn parse_ply_bytes(bytes: &[u8]) -> Result<ParsedPointCloud, String> {
    if !bytes.starts_with(b"ply") {
        return Err("missing 'ply' magic header".to_string());
    }

    let mut pos = 0usize;
    let mut format_str: Option<String> = None;
    let mut in_vertex = false;
    let mut vertex_count: Option<usize> = None;
    let mut props: Vec<(String, PcdFieldType, usize)> = Vec::new();
    let mut data_offset: Option<usize> = None;

    while pos < bytes.len() {
        let line_end = bytes[pos..]
            .iter()
            .position(|&b| b == b'\n')
            .map(|p| pos + p)
            .unwrap_or(bytes.len());
        let line_raw = &bytes[pos..line_end];
        let next_pos = if line_end < bytes.len() {
            line_end + 1
        } else {
            bytes.len()
        };
        let line = std::str::from_utf8(line_raw)
            .map_err(|e| format!("invalid UTF-8 in PLY header: {e}"))?
            .trim();
        pos = next_pos;

        if line.is_empty() || line.starts_with("comment") || line == "ply" {
            continue;
        }
        if line == "end_header" {
            data_offset = Some(pos);
            break;
        }
        let toks: Vec<&str> = line.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }
        match toks[0] {
            "format" if toks.len() >= 2 => {
                format_str = Some(toks[1].to_ascii_lowercase());
            }
            "element" if toks.len() >= 3 => {
                if toks[1] == "vertex" {
                    in_vertex = true;
                    vertex_count = Some(
                        toks[2]
                            .parse::<usize>()
                            .map_err(|e| format!("invalid PLY vertex count: {e}"))?,
                    );
                } else {
                    in_vertex = false;
                }
            }
            "property" if in_vertex && toks.len() >= 3 => {
                if toks[1] == "list" {
                    return Err("list property inside PLY vertex element is unsupported".to_string());
                }
                let (ftype, fsize) = match toks[1] {
                    "float" | "float32" => (PcdFieldType::Float, 4),
                    "double" | "float64" => (PcdFieldType::Float, 8),
                    "char" | "int8" => (PcdFieldType::Signed, 1),
                    "short" | "int16" => (PcdFieldType::Signed, 2),
                    "int" | "int32" => (PcdFieldType::Signed, 4),
                    "uchar" | "uint8" => (PcdFieldType::Unsigned, 1),
                    "ushort" | "uint16" => (PcdFieldType::Unsigned, 2),
                    "uint" | "uint32" => (PcdFieldType::Unsigned, 4),
                    other => return Err(format!("unsupported PLY property type '{other}'")),
                };
                props.push((toks[2].to_ascii_lowercase(), ftype, fsize));
            }
            _ => {}
        }
        if pos > 64 * 1024 {
            return Err("PLY header exceeded 64KB without end_header".to_string());
        }
    }

    let data_offset = data_offset.ok_or_else(|| "missing end_header in PLY".to_string())?;
    let fmt = format_str.ok_or_else(|| "missing format in PLY header".to_string())?;
    let n = vertex_count.ok_or_else(|| "missing 'element vertex' in PLY header".to_string())?;
    if n == 0 || n > MAX_POINTS_CAP {
        return Err(format!("invalid PLY vertex count: {n}"));
    }

    let x_idx = props
        .iter()
        .position(|p| p.0 == "x")
        .ok_or_else(|| "PLY missing 'x' property".to_string())?;
    let y_idx = props
        .iter()
        .position(|p| p.0 == "y")
        .ok_or_else(|| "PLY missing 'y' property".to_string())?;
    let z_idx = props
        .iter()
        .position(|p| p.0 == "z")
        .ok_or_else(|| "PLY missing 'z' property".to_string())?;
    let i_idx = props
        .iter()
        .position(|p| p.0 == "intensity" || p.0 == "reflectance" || p.0 == "scalar_intensity");

    let payload = &bytes[data_offset..];
    let mut raw_pts = Vec::with_capacity(n);

    match fmt.as_str() {
        "ascii" => {
            let text = std::str::from_utf8(payload)
                .map_err(|e| format!("invalid UTF-8 in PLY ascii body: {e}"))?;
            for line in text.lines().take(n) {
                let l = line.trim();
                if l.is_empty() {
                    continue;
                }
                let toks: Vec<&str> = l.split_whitespace().collect();
                if toks.len() < props.len() {
                    return Err(format!(
                        "PLY ascii vertex row has {} columns, expected {}",
                        toks.len(),
                        props.len()
                    ));
                }
                let x = parse_ascii_f32(toks[x_idx])?;
                let y = parse_ascii_f32(toks[y_idx])?;
                let z = parse_ascii_f32(toks[z_idx])?;
                let inten = match i_idx {
                    Some(idx) => parse_ascii_f32(toks[idx]).unwrap_or(0.65),
                    None => 0.65,
                };
                raw_pts.push([x, y, z, inten]);
            }
            if raw_pts.is_empty() {
                return Err("PLY ascii body contained no vertices".to_string());
            }
            finalize_point_cloud(raw_pts, n, i_idx.is_some(), "ply_ascii".to_string())
        }
        "binary_little_endian" => {
            let mut offsets = Vec::with_capacity(props.len());
            let mut stride = 0usize;
            for (_, _, sz) in &props {
                offsets.push(stride);
                stride = stride.checked_add(*sz).ok_or("PLY stride overflow")?;
            }
            let needed = n.checked_mul(stride).ok_or("PLY payload overflow")?;
            if payload.len() < needed {
                return Err(format!(
                    "PLY binary_little_endian truncated: need {needed} bytes, got {}",
                    payload.len()
                ));
            }
            for p in 0..n {
                let base = p * stride;
                let x = read_scalar_le(payload, base + offsets[x_idx], props[x_idx].1, props[x_idx].2)?;
                let y = read_scalar_le(payload, base + offsets[y_idx], props[y_idx].1, props[y_idx].2)?;
                let z = read_scalar_le(payload, base + offsets[z_idx], props[z_idx].1, props[z_idx].2)?;
                let inten = match i_idx {
                    Some(idx) => {
                        read_scalar_le(payload, base + offsets[idx], props[idx].1, props[idx].2)?
                    }
                    None => 0.65,
                };
                raw_pts.push([x, y, z, inten]);
            }
            finalize_point_cloud(
                raw_pts,
                n,
                i_idx.is_some(),
                "ply_binary_little_endian".to_string(),
            )
        }
        other => Err(format!("unsupported PLY format: '{other}'")),
    }
}

/// Fast check for whether a PLY buffer contains standard 3D Gaussian Splatting properties
/// (`f_dc_0`, `scale_0`, `rot_0`, `opacity`).
pub fn is_gaussian_ply_bytes(bytes: &[u8]) -> bool {
    if !bytes.starts_with(b"ply") {
        return false;
    }
    let header_slice = &bytes[..bytes.len().min(8192)];
    let text = String::from_utf8_lossy(header_slice);
    text.contains("f_dc_0") && text.contains("scale_0") && text.contains("rot_0")
}

/// Parses a standard 3D Gaussian Splatting `.ply` (`ascii` or `binary_little_endian`)
/// with properties `x, y, z, f_dc_0..2, scale_0..2, rot_0..3, opacity` into `Vec<GaussianSplat>`.
///
/// Output per splat (`[f32; 14]`): `[cx, cy, cz, sx, sy, sz, qx, qy, qz, qw, r, g, b, opacity]`.
pub fn parse_gaussian_ply_bytes(bytes: &[u8]) -> Result<Vec<GaussianSplat>, String> {
    if !bytes.starts_with(b"ply") {
        return Err("missing 'ply' magic header".to_string());
    }

    let mut pos = 0usize;
    let mut format_str: Option<String> = None;
    let mut in_vertex = false;
    let mut vertex_count: Option<usize> = None;
    let mut props: Vec<(String, PcdFieldType, usize)> = Vec::new();
    let mut data_offset: Option<usize> = None;

    while pos < bytes.len() {
        let line_end = bytes[pos..]
            .iter()
            .position(|&b| b == b'\n')
            .map(|p| pos + p)
            .unwrap_or(bytes.len());
        let line_raw = &bytes[pos..line_end];
        let next_pos = if line_end < bytes.len() {
            line_end + 1
        } else {
            bytes.len()
        };
        let line = std::str::from_utf8(line_raw)
            .map_err(|e| format!("invalid UTF-8 in 3DGS PLY header: {e}"))?
            .trim();
        pos = next_pos;

        if line.is_empty() || line.starts_with("comment") || line == "ply" {
            continue;
        }
        if line == "end_header" {
            data_offset = Some(pos);
            break;
        }
        let toks: Vec<&str> = line.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }
        match toks[0] {
            "format" if toks.len() >= 2 => {
                format_str = Some(toks[1].to_ascii_lowercase());
            }
            "element" if toks.len() >= 3 => {
                if toks[1] == "vertex" {
                    in_vertex = true;
                    vertex_count = Some(
                        toks[2]
                            .parse::<usize>()
                            .map_err(|e| format!("invalid 3DGS PLY vertex count: {e}"))?,
                    );
                } else {
                    in_vertex = false;
                }
            }
            "property" if in_vertex && toks.len() >= 3 => {
                if toks[1] == "list" {
                    return Err("list property inside 3DGS PLY vertex is unsupported".to_string());
                }
                let (ftype, fsize) = match toks[1] {
                    "float" | "float32" => (PcdFieldType::Float, 4),
                    "double" | "float64" => (PcdFieldType::Float, 8),
                    "char" | "int8" => (PcdFieldType::Signed, 1),
                    "short" | "int16" => (PcdFieldType::Signed, 2),
                    "int" | "int32" => (PcdFieldType::Signed, 4),
                    "uchar" | "uint8" => (PcdFieldType::Unsigned, 1),
                    "ushort" | "uint16" => (PcdFieldType::Unsigned, 2),
                    "uint" | "uint32" => (PcdFieldType::Unsigned, 4),
                    other => return Err(format!("unsupported 3DGS PLY property type '{other}'")),
                };
                props.push((toks[2].to_ascii_lowercase(), ftype, fsize));
            }
            _ => {}
        }
        if pos > 64 * 1024 {
            return Err("3DGS PLY header exceeded 64KB without end_header".to_string());
        }
    }

    let data_offset = data_offset.ok_or_else(|| "missing end_header in 3DGS PLY".to_string())?;
    let fmt = format_str.ok_or_else(|| "missing format in 3DGS PLY header".to_string())?;
    let n = vertex_count.ok_or_else(|| "missing 'element vertex' in 3DGS PLY".to_string())?;
    if n == 0 || n > MAX_POINTS_CAP {
        return Err(format!("invalid 3DGS PLY vertex count: {n}"));
    }

    let find = |name: &str| props.iter().position(|p| p.0 == name);
    let ix = find("x").ok_or_else(|| "3DGS PLY missing 'x'".to_string())?;
    let iy = find("y").ok_or_else(|| "3DGS PLY missing 'y'".to_string())?;
    let iz = find("z").ok_or_else(|| "3DGS PLY missing 'z'".to_string())?;
    let if0 = find("f_dc_0").ok_or_else(|| "3DGS PLY missing 'f_dc_0'".to_string())?;
    let if1 = find("f_dc_1").ok_or_else(|| "3DGS PLY missing 'f_dc_1'".to_string())?;
    let if2 = find("f_dc_2").ok_or_else(|| "3DGS PLY missing 'f_dc_2'".to_string())?;
    let is0 = find("scale_0").ok_or_else(|| "3DGS PLY missing 'scale_0'".to_string())?;
    let is1 = find("scale_1").ok_or_else(|| "3DGS PLY missing 'scale_1'".to_string())?;
    let is2 = find("scale_2").ok_or_else(|| "3DGS PLY missing 'scale_2'".to_string())?;
    let ir0 = find("rot_0").ok_or_else(|| "3DGS PLY missing 'rot_0'".to_string())?;
    let ir1 = find("rot_1").ok_or_else(|| "3DGS PLY missing 'rot_1'".to_string())?;
    let ir2 = find("rot_2").ok_or_else(|| "3DGS PLY missing 'rot_2'".to_string())?;
    let ir3 = find("rot_3").ok_or_else(|| "3DGS PLY missing 'rot_3'".to_string())?;
    let iop = find("opacity").ok_or_else(|| "3DGS PLY missing 'opacity'".to_string())?;

    const SH_C0: f32 = 0.28209479177387814;
    let build_splat = |vals: [f32; 14]| -> Option<GaussianSplat> {
        let [cx, cy, cz, f0, f1, f2, s0, s1, s2, r0, r1, r2, r3, raw_op] = vals;
        if !(cx.is_finite() && cy.is_finite() && cz.is_finite()) {
            return None;
        }
        let sx = s0.clamp(-8.0, 4.0).exp();
        let sy = s1.clamp(-8.0, 4.0).exp();
        let sz = s2.clamp(-8.0, 4.0).exp();
        // Standard 3DGS PLY stores rot_0..3 as (w, x, y, z) -> convert to (qx, qy, qz, qw)
        let qn = (r0 * r0 + r1 * r1 + r2 * r2 + r3 * r3).sqrt();
        let (qx, qy, qz, qw) = if qn > 1e-8 {
            (r1 / qn, r2 / qn, r3 / qn, r0 / qn)
        } else {
            (0.0, 0.0, 0.0, 1.0)
        };
        let r = (0.5 + SH_C0 * f0).clamp(0.0, 1.0);
        let g = (0.5 + SH_C0 * f1).clamp(0.0, 1.0);
        let b = (0.5 + SH_C0 * f2).clamp(0.0, 1.0);
        let opacity = (1.0 / (1.0 + (-raw_op.clamp(-12.0, 12.0)).exp())).clamp(0.0, 1.0);
        Some([cx, cy, cz, sx, sy, sz, qx, qy, qz, qw, r, g, b, opacity])
    };

    let payload = &bytes[data_offset..];
    let mut out = Vec::with_capacity(n);

    match fmt.as_str() {
        "ascii" => {
            let text = std::str::from_utf8(payload)
                .map_err(|e| format!("invalid UTF-8 in 3DGS PLY ascii body: {e}"))?;
            for line in text.lines().take(n) {
                let l = line.trim();
                if l.is_empty() {
                    continue;
                }
                let toks: Vec<&str> = l.split_whitespace().collect();
                if toks.len() < props.len() {
                    return Err("3DGS PLY ascii row truncated".to_string());
                }
                let vals = [
                    parse_ascii_f32(toks[ix])?,
                    parse_ascii_f32(toks[iy])?,
                    parse_ascii_f32(toks[iz])?,
                    parse_ascii_f32(toks[if0])?,
                    parse_ascii_f32(toks[if1])?,
                    parse_ascii_f32(toks[if2])?,
                    parse_ascii_f32(toks[is0])?,
                    parse_ascii_f32(toks[is1])?,
                    parse_ascii_f32(toks[is2])?,
                    parse_ascii_f32(toks[ir0])?,
                    parse_ascii_f32(toks[ir1])?,
                    parse_ascii_f32(toks[ir2])?,
                    parse_ascii_f32(toks[ir3])?,
                    parse_ascii_f32(toks[iop])?,
                ];
                if let Some(s) = build_splat(vals) {
                    out.push(s);
                }
            }
        }
        "binary_little_endian" => {
            let mut offsets = Vec::with_capacity(props.len());
            let mut stride = 0usize;
            for (_, _, sz) in &props {
                offsets.push(stride);
                stride = stride.checked_add(*sz).ok_or("3DGS PLY stride overflow")?;
            }
            let needed = n.checked_mul(stride).ok_or("3DGS PLY payload overflow")?;
            if payload.len() < needed {
                return Err(format!(
                    "3DGS PLY binary truncated: need {needed} bytes, got {}",
                    payload.len()
                ));
            }
            let rd = |base: usize, idx: usize| -> Result<f32, String> {
                read_scalar_le(payload, base + offsets[idx], props[idx].1, props[idx].2)
            };
            for p in 0..n {
                let base = p * stride;
                let vals = [
                    rd(base, ix)?,
                    rd(base, iy)?,
                    rd(base, iz)?,
                    rd(base, if0)?,
                    rd(base, if1)?,
                    rd(base, if2)?,
                    rd(base, is0)?,
                    rd(base, is1)?,
                    rd(base, is2)?,
                    rd(base, ir0)?,
                    rd(base, ir1)?,
                    rd(base, ir2)?,
                    rd(base, ir3)?,
                    rd(base, iop)?,
                ];
                if let Some(s) = build_splat(vals) {
                    out.push(s);
                }
            }
        }
        other => return Err(format!("unsupported 3DGS PLY format '{other}'")),
    }

    if out.is_empty() {
        return Err("3DGS PLY contained 0 valid splats".to_string());
    }
    Ok(out)
}

/// Parses a KITTI Velodyne `.bin` point cloud (`N * 4 * f32` little-endian `[x, y, z, intensity]`).
pub fn parse_kitti_bin_bytes(bytes: &[u8]) -> Result<ParsedPointCloud, String> {
    if bytes.len() < 16 || bytes.len() % 16 != 0 {
        return Err(format!(
            "invalid KITTI .bin byte length {} (must be non-empty multiple of 16)",
            bytes.len()
        ));
    }
    let count = bytes.len() / 16;
    if count > MAX_POINTS_CAP {
        return Err(format!("KITTI .bin point count {count} exceeds cap"));
    }
    let mut raw_pts = Vec::with_capacity(count);
    for chunk in bytes.chunks_exact(16) {
        let x = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        let y = f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
        let z = f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
        let i = f32::from_le_bytes([chunk[12], chunk[13], chunk[14], chunk[15]]);
        raw_pts.push([x, y, z, i]);
    }
    finalize_point_cloud(raw_pts, count, true, "kitti_bin".to_string())
}

/// Parses a KITTI 3×4 SE(3) camera-frame trajectory (`12 floats/line`), converting to ROS Z-up:
/// `rx = tz`, `ry = -tx`, `rz = -ty`, and extracting yaw in ROS world frame.
pub fn parse_kitti_poses_str(text: &str) -> Result<Vec<TrajectoryPose>, String> {
    let mut poses = Vec::new();
    for (line_no, raw_line) in text.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let vals: Vec<f64> = line
            .split_whitespace()
            .map(|t| {
                t.parse::<f64>()
                    .map_err(|e| format!("KITTI pose line {} invalid float '{t}': {e}", line_no + 1))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if vals.len() != 12 {
            return Err(format!(
                "KITTI pose line {} has {} values (expected 12)",
                line_no + 1,
                vals.len()
            ));
        }
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(format!("KITTI pose line {} contains non-finite value", line_no + 1));
        }
        let r02 = vals[2];
        let tx = vals[3];
        let r12 = vals[6];
        let ty = vals[7];
        let r22 = vals[10];
        let tz = vals[11];

        // KITTI camera (X_right, Y_down, Z_fwd) -> ROS Z-up (X_fwd, Y_left, Z_up)
        let rx = tz;
        let ry = -tx;
        let rz = -ty;

        // Forward axis in ROS Z-up is (r22, -r02, -r12)
        let yaw_rad = (-r02).atan2(r22);
        let pitch_rad = (-r12).clamp(-1.0, 1.0).asin();
        let quat_xyzw = euler_zyx_to_quat(yaw_rad, pitch_rad, 0.0);
        let ts_ns = (poses.len() as u64) * 100_000_000; // 10 Hz KITTI cadence

        poses.push(TrajectoryPose {
            ts_ns,
            pos: [rx, ry, rz],
            quat_xyzw,
            yaw_rad,
        });
    }
    if poses.is_empty() {
        return Err("KITTI pose file contained 0 valid poses".to_string());
    }
    Ok(poses)
}

/// Parses a TUM RGB-D trajectory (`timestamp tx ty tz qx qy qz qw`), skipping `#` comments.
pub fn parse_tum_poses_str(text: &str) -> Result<Vec<TrajectoryPose>, String> {
    let mut poses = Vec::new();
    for (line_no, raw_line) in text.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let vals: Vec<f64> = line
            .split_whitespace()
            .map(|t| {
                t.parse::<f64>()
                    .map_err(|e| format!("TUM pose line {} invalid float '{t}': {e}", line_no + 1))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if vals.len() != 8 {
            return Err(format!(
                "TUM pose line {} has {} values (expected 8)",
                line_no + 1,
                vals.len()
            ));
        }
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(format!("TUM pose line {} contains non-finite value", line_no + 1));
        }
        let ts_sec = vals[0];
        if ts_sec < 0.0 {
            return Err(format!("TUM pose line {} has negative timestamp", line_no + 1));
        }
        let ts_ns = (ts_sec * 1_000_000_000.0).round() as u64;
        let pos = [vals[1], vals[2], vals[3]];
        let q = quat_normalize([vals[4], vals[5], vals[6], vals[7]]);
        let (yaw_rad, _, _) = quat_to_euler_zyx(q);

        poses.push(TrajectoryPose {
            ts_ns,
            pos,
            quat_xyzw: q,
            yaw_rad,
        });
    }
    if poses.is_empty() {
        return Err("TUM pose file contained 0 valid poses".to_string());
    }
    Ok(poses)
}

/// Associates estimated TUM poses to nearest-neighbor ground-truth poses within `max_diff_ns`.
/// Returns `(est_idx, gt_idx)` pairs.
pub fn associate_tum_trajectories(
    est: &[TrajectoryPose],
    gt: &[TrajectoryPose],
    max_diff_ns: u64,
) -> Vec<(usize, usize)> {
    if est.is_empty() || gt.is_empty() {
        return Vec::new();
    }
    let mut pairs = Vec::with_capacity(est.len());
    let mut gt_idx = 0usize;
    for (ei, ep) in est.iter().enumerate() {
        while gt_idx + 1 < gt.len() && gt[gt_idx + 1].ts_ns <= ep.ts_ns {
            gt_idx += 1;
        }
        let d0 = gt[gt_idx].ts_ns.abs_diff(ep.ts_ns);
        let (best_gi, best_d) = if gt_idx + 1 < gt.len() {
            let d1 = gt[gt_idx + 1].ts_ns.abs_diff(ep.ts_ns);
            if d1 < d0 {
                (gt_idx + 1, d1)
            } else {
                (gt_idx, d0)
            }
        } else {
            (gt_idx, d0)
        };
        if best_d <= max_diff_ns {
            pairs.push((ei, best_gi));
        }
    }
    pairs
}

/// Closed-form Horn (1987) SE(3) rigid alignment (pure rotation + translation, exact 1:1 metric scale).
///
/// Finds `(quat_xyzw, translation)` minimizing `sum || R * est[i] + t - gt[i] ||^2` and returns
/// `(quat_xyzw, translation, aligned_est)`.
pub fn align_trajectories_se3(
    est: &[[f64; 3]],
    gt: &[[f64; 3]],
) -> ([f64; 4], [f64; 3], Vec<[f64; 3]>) {
    let n = est.len().min(gt.len());
    if n < 3 {
        return ([0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0], est.to_vec());
    }
    let inv_n = 1.0 / n as f64;
    let mut mu_e = [0.0f64; 3];
    let mut mu_g = [0.0f64; 3];
    for i in 0..n {
        for k in 0..3 {
            mu_e[k] += est[i][k];
            mu_g[k] += gt[i][k];
        }
    }
    for k in 0..3 {
        mu_e[k] *= inv_n;
        mu_g[k] *= inv_n;
    }

    // Cross-covariance matrix S = sum (e_i - mu_e)(g_i - mu_g)^T
    let mut s = [[0.0f64; 3]; 3];
    for i in 0..n {
        let e = [est[i][0] - mu_e[0], est[i][1] - mu_e[1], est[i][2] - mu_e[2]];
        let g = [gt[i][0] - mu_g[0], gt[i][1] - mu_g[1], gt[i][2] - mu_g[2]];
        for r in 0..3 {
            for c in 0..3 {
                s[r][c] += e[r] * g[c];
            }
        }
    }

    let sxx = s[0][0];
    let sxy = s[0][1];
    let sxz = s[0][2];
    let syx = s[1][0];
    let syy = s[1][1];
    let syz = s[1][2];
    let szx = s[2][0];
    let szy = s[2][1];
    let szz = s[2][2];

    // Horn's 4x4 symmetric matrix N (w, x, y, z ordering)
    let mut mat = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];
    let mut v = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];

    // Cyclic Jacobi eigendecomposition for 4x4 real symmetric matrix
    for _ in 0..40 {
        let mut p = 0usize;
        let mut q = 1usize;
        let mut max_off = 0.0f64;
        for r in 0..4 {
            for c in (r + 1)..4 {
                let a = mat[r][c].abs();
                if a > max_off {
                    max_off = a;
                    p = r;
                    q = c;
                }
            }
        }
        if max_off < 1e-14 {
            break;
        }
        let app = mat[p][p];
        let aqq = mat[q][q];
        let apq = mat[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let sn = t * c;

        mat[p][p] = app - t * apq;
        mat[q][q] = aqq + t * apq;
        mat[p][q] = 0.0;
        mat[q][p] = 0.0;

        for k in 0..4 {
            if k != p && k != q {
                let akp = mat[k][p];
                let akq = mat[k][q];
                mat[k][p] = c * akp - sn * akq;
                mat[p][k] = mat[k][p];
                mat[k][q] = sn * akp + c * akq;
                mat[q][k] = mat[k][q];
            }
        }
        for row in &mut v {
            let vip = row[p];
            let viq = row[q];
            row[p] = c * vip - sn * viq;
            row[q] = sn * vip + c * viq;
        }
    }

    // Largest eigenvalue column is optimal unit quaternion [w, x, y, z]
    let mut best_col = 0usize;
    let mut best_eval = mat[0][0];
    for c in 1..4 {
        if mat[c][c] > best_eval {
            best_eval = mat[c][c];
            best_col = c;
        }
    }
    let quat_xyzw = quat_normalize([
        v[1][best_col],
        v[2][best_col],
        v[3][best_col],
        v[0][best_col],
    ]);

    let rot_mu_e = rotate_vec3(quat_xyzw, mu_e);
    let trans = [
        mu_g[0] - rot_mu_e[0],
        mu_g[1] - rot_mu_e[1],
        mu_g[2] - rot_mu_e[2],
    ];

    let aligned = est
        .iter()
        .map(|&p| {
            let r = rotate_vec3(quat_xyzw, p);
            [r[0] + trans[0], r[1] + trans[1], r[2] + trans[2]]
        })
        .collect();

    (quat_xyzw, trans, aligned)
}

/// Fast header-only peek for PCD point count & data mode (for instant dataset discovery).
fn peek_pcd_summary(path: &Path) -> Option<(usize, String)> {
    use std::io::Read;
    let mut file = fs::File::open(path).ok()?;
    let mut buf = [0u8; 4096];
    let n = file.read(&mut buf).ok()?;
    let hdr = parse_pcd_header(&buf[..n]).ok()?;
    Some((hdr.points, format!("pcd_{}", hdr.data_mode)))
}

/// Fast header-only peek for PLY vertex count & format.
fn peek_ply_summary(path: &Path) -> Option<(usize, String)> {
    use std::io::Read;
    let mut file = fs::File::open(path).ok()?;
    let mut buf = [0u8; 4096];
    let n = file.read(&mut buf).ok()?;
    let text = String::from_utf8_lossy(&buf[..n]);
    let mut fmt = "ply".to_string();
    let mut count = 0usize;
    for line in text.lines() {
        let l = line.trim();
        if l == "end_header" {
            break;
        }
        let toks: Vec<&str> = l.split_whitespace().collect();
        if toks.first() == Some(&"format") && toks.len() >= 2 {
            fmt = format!("ply_{}", toks[1]);
        } else if toks.first() == Some(&"element") && toks.get(1) == Some(&"vertex") && toks.len() >= 3
        {
            count = toks[2].parse().unwrap_or(0);
        }
    }
    if count > 0 {
        Some((count, fmt))
    } else {
        None
    }
}

fn count_non_comment_lines(path: &Path) -> (usize, Option<usize>) {
    let Ok(text) = fs::read_to_string(path) else {
        return (0, None);
    };
    let mut count = 0usize;
    let mut first_cols: Option<usize> = None;
    for line in text.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        if first_cols.is_none() {
            first_cols = Some(l.split_whitespace().count());
        }
        count += 1;
    }
    (count, first_cols)
}

fn sanitize_id(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
        } else if ch == '_' || ch == '-' || ch == '.' {
            out.push('_');
        }
    }
    out.trim_matches('_').to_string()
}

/// Recursively scans `dir` (up to depth 3) and returns crisp summaries for all recognized
/// open-source datasets (PCD/PLY/BIN point clouds, paired KITTI/TUM trajectories, and MCAP files).
pub fn discover_open_datasets(dir: &Path) -> Vec<OpenDatasetSummary> {
    if !dir.is_dir() {
        return Vec::new();
    }
    let mut dirs_to_files: BTreeMap<PathBuf, Vec<PathBuf>> = BTreeMap::new();
    collect_files_recursive(dir, 0, 3, &mut dirs_to_files);

    let mut out = Vec::new();
    let mut used_ids: BTreeSet<String> = BTreeSet::new();

    for (folder, files) in dirs_to_files {
        let folder_name = folder
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("dataset");

        // 1. Pair trajectory `.txt` files inside the same folder (e.g., KITTI_00_ORB + KITTI_00_gt,
        //    fr2_desk_ORB + fr2_desk_groundtruth)
        let txt_files: Vec<&PathBuf> = files
            .iter()
            .filter(|p| {
                p.extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("txt"))
            })
            .collect();

        let mut consumed_txt: BTreeSet<PathBuf> = BTreeSet::new();
        if !txt_files.is_empty() {
            let gt_file = txt_files.iter().copied().find(|p| {
                let name = p
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("")
                    .to_ascii_lowercase();
                name.contains("groundtruth") || name.ends_with("_gt.txt") || name == "gt.txt"
            });
            let est_file = txt_files.iter().copied().find(|p| Some(*p) != gt_file);

            if let Some(primary) = est_file.or(gt_file) {
                let (frames, cols) = count_non_comment_lines(primary);
                let fmt = match cols {
                    Some(12) => Some("kitti_pose"),
                    Some(8) => Some("tum_pose"),
                    _ => None,
                };
                if let Some(fmt_str) = fmt {
                    if frames > 0 {
                        let size_primary = fs::metadata(primary).map(|m| m.len()).unwrap_or(0);
                        let size_gt = gt_file
                            .filter(|g| *g != primary)
                            .and_then(|g| fs::metadata(g).ok())
                            .map(|m| m.len())
                            .unwrap_or(0);
                        let paired_gt = gt_file
                            .filter(|g| *g != primary)
                            .map(|g| g.display().to_string());

                        let base_id = if folder != dir {
                            sanitize_id(folder_name)
                        } else {
                            sanitize_id(
                                primary
                                    .file_stem()
                                    .and_then(|s| s.to_str())
                                    .unwrap_or("trajectory"),
                            )
                        };
                        let id = unique_id(base_id, &mut used_ids);
                        let name = match fmt_str {
                            "kitti_pose" => format!(
                                "{} (KITTI 3×4 SE(3){})",
                                folder_name.to_ascii_uppercase(),
                                if paired_gt.is_some() { " + GT" } else { "" }
                            ),
                            _ => format!(
                                "{} (TUM RGB-D{})",
                                folder_name,
                                if paired_gt.is_some() { " + GT" } else { "" }
                            ),
                        };
                        let summary_text = format!(
                            "{} frames ({}{})",
                            frames,
                            fmt_str,
                            if paired_gt.is_some() {
                                ", paired GT for real ATE/RPE"
                            } else {
                                ""
                            }
                        );
                        out.push(OpenDatasetSummary {
                            id,
                            name,
                            format: fmt_str.to_string(),
                            category: "trajectory".to_string(),
                            path: primary.display().to_string(),
                            gt_path: paired_gt,
                            size_bytes: size_primary + size_gt,
                            summary_text,
                            points_or_frames: frames,
                        });
                        consumed_txt.insert(primary.clone());
                        if let Some(g) = gt_file {
                            consumed_txt.insert(g.clone());
                        }
                    }
                }
            }
        }

        // 2. Remaining standalone files (.pcd, .ply, .bin, .mcap, or unconsumed .txt)
        for p in &files {
            if consumed_txt.contains(p) {
                continue;
            }
            let ext = p
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let fname = p
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("dataset")
                .to_string();
            let stem = p
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("dataset");
            let size_bytes = fs::metadata(p).map(|m| m.len()).unwrap_or(0);

            match ext.as_str() {
                "pcd" => {
                    if let Some((pts, fmt)) = peek_pcd_summary(p) {
                        let id = unique_id(sanitize_id(stem), &mut used_ids);
                        out.push(OpenDatasetSummary {
                            id,
                            name: fname,
                            format: fmt.clone(),
                            category: "pointcloud".to_string(),
                            path: p.display().to_string(),
                            gt_path: None,
                            size_bytes,
                            summary_text: format!("{pts} pts ({fmt})"),
                            points_or_frames: pts,
                        });
                    }
                }
                "ply" => {
                    if let Some((pts, fmt)) = peek_ply_summary(p) {
                        let id = unique_id(sanitize_id(stem), &mut used_ids);
                        out.push(OpenDatasetSummary {
                            id,
                            name: fname,
                            format: fmt.clone(),
                            category: "pointcloud".to_string(),
                            path: p.display().to_string(),
                            gt_path: None,
                            size_bytes,
                            summary_text: format!("{pts} pts ({fmt})"),
                            points_or_frames: pts,
                        });
                    }
                }
                "bin" if size_bytes >= 16 && size_bytes % 16 == 0 => {
                    let pts = (size_bytes / 16) as usize;
                    let id = unique_id(sanitize_id(stem), &mut used_ids);
                    out.push(OpenDatasetSummary {
                        id,
                        name: fname,
                        format: "kitti_bin".to_string(),
                        category: "pointcloud".to_string(),
                        path: p.display().to_string(),
                        gt_path: None,
                        size_bytes,
                        summary_text: format!("{pts} pts (KITTI Velodyne .bin)"),
                        points_or_frames: pts,
                    });
                }
                "mcap" => {
                    if let Ok(rec) = McapRecording::from_file(p) {
                        let id = unique_id(sanitize_id(stem), &mut used_ids);
                        let msg_count = rec.messages.len();
                        let topic_count = rec.topics().len();
                        out.push(OpenDatasetSummary {
                            id,
                            name: fname,
                            format: "mcap_v0".to_string(),
                            category: "mcap".to_string(),
                            path: p.display().to_string(),
                            gt_path: None,
                            size_bytes,
                            summary_text: format!("{msg_count} msgs, {topic_count} topics (MCAP v0)"),
                            points_or_frames: msg_count,
                        });
                    }
                }
                "bag" => {
                    if let Ok(bag) = Ros1Bag::from_file(p) {
                        let id = unique_id(sanitize_id(stem), &mut used_ids);
                        let msg_count = bag.messages.len();
                        let topic_count = bag.topic_summaries().len();
                        out.push(OpenDatasetSummary {
                            id,
                            name: fname,
                            format: "rosbag_v2".to_string(),
                            category: "rosbag1".to_string(),
                            path: p.display().to_string(),
                            gt_path: None,
                            size_bytes,
                            summary_text: format!("{msg_count} msgs, {topic_count} topics (ROS 1 .bag v2.0)"),
                            points_or_frames: msg_count,
                        });
                    }
                }
                _ => {}
            }
        }
    }

    out.sort_by(|a, b| a.id.cmp(&b.id));
    out
}

fn unique_id(base: String, used: &mut BTreeSet<String>) -> String {
    let base = if base.is_empty() {
        "dataset".to_string()
    } else {
        base
    };
    if used.insert(base.clone()) {
        return base;
    }
    for k in 2..1000 {
        let cand = format!("{base}_{k}");
        if used.insert(cand.clone()) {
            return cand;
        }
    }
    base
}

fn collect_files_recursive(
    dir: &Path,
    depth: usize,
    max_depth: usize,
    out: &mut BTreeMap<PathBuf, Vec<PathBuf>>,
) {
    let Ok(rd) = fs::read_dir(dir) else {
        return;
    };
    let mut files = Vec::new();
    let mut subdirs = Vec::new();
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_file() {
            files.push(p);
        } else if p.is_dir() && depth < max_depth {
            subdirs.push(p);
        }
    }
    files.sort();
    subdirs.sort();
    if !files.is_empty() {
        out.insert(dir.to_path_buf(), files);
    }
    for sub in subdirs {
        collect_files_recursive(&sub, depth + 1, max_depth, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_pcd_ascii_and_binary_and_ply_and_kitti_bin() {
        // PCD ASCII with NaN filtering + intensity normalization
        let pcd_ascii = b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n1.0 2.0 3.0 100.0\nnan 0.0 0.0 50.0\n-1.0 0.5 2.0 200.0\n";
        let pc = parse_pcd_bytes(pcd_ascii).expect("pcd ascii");
        assert_eq!(pc.total_points, 3);
        assert_eq!(pc.valid_points, 2);
        assert_eq!(pc.nan_filtered, 1);
        assert!((pc.points[0][3] - 0.5).abs() < 1e-5);
        assert!((pc.points[1][3] - 1.0).abs() < 1e-5);

        // PCD binary AoS
        let mut pcd_bin = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n".to_vec();
        for v in [1.0f32, 2.0, 3.0, -4.0, 5.0, 6.0] {
            pcd_bin.extend_from_slice(&v.to_le_bytes());
        }
        let pc_bin = parse_pcd_bytes(&pcd_bin).expect("pcd bin");
        assert_eq!(pc_bin.valid_points, 2);
        assert_eq!(pc_bin.min_xyz, [-4.0, 2.0, 3.0]);
        assert_eq!(pc_bin.max_xyz, [1.0, 5.0, 6.0]);

        // PLY binary_little_endian
        let mut ply = b"ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n".to_vec();
        for v in [0.5f32, -0.5, 1.0, 2.0, 3.0, 4.0] {
            ply.extend_from_slice(&v.to_le_bytes());
        }
        let pc_ply = parse_ply_bytes(&ply).expect("ply bin");
        assert_eq!(pc_ply.valid_points, 2);
        assert_eq!(pc_ply.format, "ply_binary_little_endian");

        // KITTI .bin
        let mut kbin = Vec::new();
        for v in [1.0f32, 2.0, 3.0, 0.8, 4.0, 5.0, 6.0, 0.2] {
            kbin.extend_from_slice(&v.to_le_bytes());
        }
        let pc_k = parse_kitti_bin_bytes(&kbin).expect("kitti bin");
        assert_eq!(pc_k.valid_points, 2);
        assert!((pc_k.points[0][3] - 0.8).abs() < 1e-6);
    }

    #[test]
    fn horn_se3_alignment_recovers_exact_rigid_transform() {
        let q_true = euler_zyx_to_quat(0.7, -0.2, 0.15);
        let t_true = [3.5, -2.2, 1.4];
        let est = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.2, -0.1],
            [2.0, 1.5, 0.3],
            [-1.2, 2.4, 0.8],
            [0.5, -1.8, 1.1],
        ];
        let gt: Vec<[f64; 3]> = est
            .iter()
            .map(|&p| {
                let r = rotate_vec3(q_true, p);
                [r[0] + t_true[0], r[1] + t_true[1], r[2] + t_true[2]]
            })
            .collect();

        let (_q, _t, aligned) = align_trajectories_se3(&est, &gt);
        for (a, g) in aligned.iter().zip(gt.iter()) {
            let err = ((a[0] - g[0]).powi(2) + (a[1] - g[1]).powi(2) + (a[2] - g[2]).powi(2)).sqrt();
            assert!(err < 1e-9, "alignment residual too large: {err}");
        }
    }

    #[test]
    fn rejects_corrupt_lzf_without_panicking() {
        assert!(lzf_decompress(&[0xFF, 0x00], 100).is_err());
        assert!(lzf_decompress(&[0x1F, 0x01], 100).is_err());
        assert!(lzf_decompress(&[0x00, 0x42], 10).is_err());
        assert!(parse_pcd_bytes(b"not a pcd").is_err());
        assert!(parse_ply_bytes(b"not a ply").is_err());
        assert!(parse_kitti_bin_bytes(&[1, 2, 3]).is_err());
        assert!(parse_kitti_poses_str("1 2 3").is_err());
        assert!(parse_tum_poses_str("bad line").is_err());
    }

    #[test]
    fn parses_gaussian_splatting_ply_ascii_and_binary() {
        let ascii_ply = b"ply\nformat ascii 1.0\nelement vertex 2\n\
            property float x\nproperty float y\nproperty float z\n\
            property float f_dc_0\nproperty float f_dc_1\nproperty float f_dc_2\n\
            property float opacity\n\
            property float scale_0\nproperty float scale_1\nproperty float scale_2\n\
            property float rot_0\nproperty float rot_1\nproperty float rot_2\nproperty float rot_3\n\
            end_header\n\
            1.0 2.0 3.0 0.5 -0.5 0.0 2.0 -1.0 -0.5 0.0 1.0 0.0 0.0 0.0\n\
            -2.0 4.0 1.5 1.0 1.0 -1.0 0.0 0.0 0.0 0.0 0.7071 0.0 0.0 0.7071\n";
        assert!(is_gaussian_ply_bytes(ascii_ply));
        let splats = parse_gaussian_ply_bytes(ascii_ply).expect("parse 3DGS ascii ply");
        assert_eq!(splats.len(), 2);
        assert!((splats[0][0] - 1.0).abs() < 1e-6);
        assert!((splats[0][3] - (-1.0f32).exp()).abs() < 1e-5);
        assert!((splats[0][9] - 1.0).abs() < 1e-5); // qw = 1
        assert!(splats[0][13] > 0.85 && splats[0][13] < 0.92); // sigmoid(2.0)

        // Binary LE 3DGS PLY
        let mut bin_ply = b"ply\nformat binary_little_endian 1.0\nelement vertex 1\n\
            property float x\nproperty float y\nproperty float z\n\
            property float f_dc_0\nproperty float f_dc_1\nproperty float f_dc_2\n\
            property float opacity\n\
            property float scale_0\nproperty float scale_1\nproperty float scale_2\n\
            property float rot_0\nproperty float rot_1\nproperty float rot_2\nproperty float rot_3\n\
            end_header\n"
            .to_vec();
        for v in [
            5.0f32, -1.0, 2.5, 0.0, 0.0, 0.0, 0.0, -2.0, -1.0, -0.5, 1.0, 0.0, 0.0, 0.0,
        ] {
            bin_ply.extend_from_slice(&v.to_le_bytes());
        }
        let bin_splats = parse_gaussian_ply_bytes(&bin_ply).expect("parse 3DGS bin ply");
        assert_eq!(bin_splats.len(), 1);
        assert!((bin_splats[0][0] - 5.0).abs() < 1e-6);
        assert!((bin_splats[0][13] - 0.5).abs() < 1e-5); // sigmoid(0.0) = 0.5
    }
}
