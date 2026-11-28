//! Pure-Rust OMG CDR (Common Data Representation) binary reader & writer for ROS 2 Humble/Jazzy.
//!
//! Supports CDR_LE (`[0x00, 0x01, 0x00, 0x00]`) and CDR_BE (`[0x00, 0x00, 0x00, 0x00]`)
//! encapsulation headers with exact 2/4/8-byte natural payload alignment.
//!
//! Implements real decoders AND matching encoders for standard ROS 2 messages:
//! - `sensor_msgs/msg/PointCloud2`
//! - `sensor_msgs/msg/LaserScan`
//! - `tf2_msgs/msg/TFMessage`
//! - `nav_msgs/msg/Odometry`
//! - `sensor_msgs/msg/JointState`
//! - `sensor_msgs/msg/CompressedImage`

use crate::tf::{euler_zyx_to_quat, quat_to_euler_zyx};
use crate::wire::{JointStatesPayload, TfBatchPayload, TfTransformWire};

pub const CDR_ENCAP_LE: [u8; 4] = [0x00, 0x01, 0x00, 0x00];
pub const CDR_ENCAP_BE: [u8; 4] = [0x00, 0x00, 0x00, 0x00];

const MAX_SEQ_LEN: usize = 64 * 1024 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endian {
    Little,
    Big,
}

/// OMG CDR cursor operating relative to byte 4 (start of serialized payload after encapsulation).
pub struct CdrReader<'a> {
    payload: &'a [u8],
    pos: usize,
    endian: Endian,
}

impl<'a> CdrReader<'a> {
    pub fn new(bytes: &'a [u8]) -> Result<Self, String> {
        if bytes.len() < 4 {
            return Err(format!("CDR buffer too short ({} bytes, need >= 4)", bytes.len()));
        }
        let rep_id = u16::from_be_bytes([bytes[0], bytes[1]]);
        let endian = match rep_id {
            0x0000 | 0x0006 | 0x0008 => Endian::Big,
            0x0001 | 0x0007 | 0x0009 => Endian::Little,
            other => {
                return Err(format!(
                    "unsupported CDR representation identifier 0x{other:04X}"
                ));
            }
        };
        Ok(Self {
            payload: &bytes[4..],
            pos: 0,
            endian,
        })
    }

    #[inline]
    pub fn endian(&self) -> Endian {
        self.endian
    }

    #[inline]
    pub fn align(&mut self, alignment: usize) -> Result<(), String> {
        let rem = self.pos % alignment;
        if rem != 0 {
            let pad = alignment - rem;
            if self.pos + pad > self.payload.len() {
                return Err(format!(
                    "CDR alignment({alignment}) exceeds buffer at pos {}",
                    self.pos
                ));
            }
            self.pos += pad;
        }
        Ok(())
    }

    #[inline]
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        if self.pos + n > self.payload.len() {
            return Err(format!(
                "CDR unexpected EOF at pos {} (need {n}, len {})",
                self.pos,
                self.payload.len()
            ));
        }
        let s = &self.payload[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    pub fn read_u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    pub fn read_i8(&mut self) -> Result<i8, String> {
        Ok(self.take(1)?[0] as i8)
    }

    pub fn read_bool(&mut self) -> Result<bool, String> {
        Ok(self.read_u8()? != 0)
    }

    pub fn read_i16(&mut self) -> Result<i16, String> {
        self.align(2)?;
        let b = self.take(2)?;
        Ok(match self.endian {
            Endian::Little => i16::from_le_bytes([b[0], b[1]]),
            Endian::Big => i16::from_be_bytes([b[0], b[1]]),
        })
    }

    pub fn read_u16(&mut self) -> Result<u16, String> {
        self.align(2)?;
        let b = self.take(2)?;
        Ok(match self.endian {
            Endian::Little => u16::from_le_bytes([b[0], b[1]]),
            Endian::Big => u16::from_be_bytes([b[0], b[1]]),
        })
    }

    pub fn read_i32(&mut self) -> Result<i32, String> {
        self.align(4)?;
        let b = self.take(4)?;
        Ok(match self.endian {
            Endian::Little => i32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            Endian::Big => i32::from_be_bytes([b[0], b[1], b[2], b[3]]),
        })
    }

    pub fn read_u32(&mut self) -> Result<u32, String> {
        self.align(4)?;
        let b = self.take(4)?;
        Ok(match self.endian {
            Endian::Little => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            Endian::Big => u32::from_be_bytes([b[0], b[1], b[2], b[3]]),
        })
    }

    pub fn read_i64(&mut self) -> Result<i64, String> {
        self.align(8)?;
        let b = self.take(8)?;
        let arr = [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]];
        Ok(match self.endian {
            Endian::Little => i64::from_le_bytes(arr),
            Endian::Big => i64::from_be_bytes(arr),
        })
    }

    pub fn read_u64(&mut self) -> Result<u64, String> {
        self.align(8)?;
        let b = self.take(8)?;
        let arr = [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]];
        Ok(match self.endian {
            Endian::Little => u64::from_le_bytes(arr),
            Endian::Big => u64::from_be_bytes(arr),
        })
    }

    pub fn read_f32(&mut self) -> Result<f32, String> {
        self.align(4)?;
        let b = self.take(4)?;
        Ok(match self.endian {
            Endian::Little => f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            Endian::Big => f32::from_be_bytes([b[0], b[1], b[2], b[3]]),
        })
    }

    pub fn read_f64(&mut self) -> Result<f64, String> {
        self.align(8)?;
        let b = self.take(8)?;
        let arr = [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]];
        Ok(match self.endian {
            Endian::Little => f64::from_le_bytes(arr),
            Endian::Big => f64::from_be_bytes(arr),
        })
    }

    pub fn read_string(&mut self) -> Result<String, String> {
        let len = self.read_u32()? as usize;
        if len > MAX_SEQ_LEN {
            return Err(format!("CDR string length {len} exceeds safety limit"));
        }
        let raw = self.take(len)?;
        let trimmed = if raw.last() == Some(&0) {
            &raw[..raw.len() - 1]
        } else {
            raw
        };
        std::str::from_utf8(trimmed)
            .map(ToString::to_string)
            .map_err(|e| format!("invalid UTF-8 in CDR string: {e}"))
    }

    pub fn read_wstring(&mut self) -> Result<String, String> {
        let byte_len = self.read_u32()? as usize;
        if byte_len > MAX_SEQ_LEN || byte_len % 2 != 0 {
            return Err(format!("invalid CDR wstring byte length {byte_len}"));
        }
        let raw = self.take(byte_len)?;
        let mut units = Vec::with_capacity(byte_len / 2);
        for chunk in raw.chunks_exact(2) {
            let u = match self.endian {
                Endian::Little => u16::from_le_bytes([chunk[0], chunk[1]]),
                Endian::Big => u16::from_be_bytes([chunk[0], chunk[1]]),
            };
            units.push(u);
        }
        if units.last() == Some(&0) {
            units.pop();
        }
        String::from_utf16(&units).map_err(|e| format!("invalid UTF-16 in CDR wstring: {e}"))
    }

    pub fn read_bytes_seq(&mut self) -> Result<Vec<u8>, String> {
        let len = self.read_u32()? as usize;
        if len > MAX_SEQ_LEN {
            return Err(format!("CDR byte sequence length {len} exceeds safety limit"));
        }
        Ok(self.take(len)?.to_vec())
    }

    pub fn read_f32_seq(&mut self) -> Result<Vec<f32>, String> {
        let count = self.read_u32()? as usize;
        if count > MAX_SEQ_LEN / 4 {
            return Err(format!("CDR f32 sequence length {count} exceeds limit"));
        }
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(self.read_f32()?);
        }
        Ok(out)
    }

    pub fn read_f64_seq(&mut self) -> Result<Vec<f64>, String> {
        let count = self.read_u32()? as usize;
        if count > MAX_SEQ_LEN / 8 {
            return Err(format!("CDR f64 sequence length {count} exceeds limit"));
        }
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(self.read_f64()?);
        }
        Ok(out)
    }

    pub fn read_string_seq(&mut self) -> Result<Vec<String>, String> {
        let count = self.read_u32()? as usize;
        if count > 1_000_000 {
            return Err(format!("CDR string sequence length {count} exceeds limit"));
        }
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(self.read_string()?);
        }
        Ok(out)
    }

    pub fn read_ros_header(&mut self) -> Result<(i32, u32, String), String> {
        let sec = self.read_i32()?;
        let nanosec = self.read_u32()?;
        let frame_id = self.read_string()?;
        Ok((sec, nanosec, frame_id))
    }
}

/// OMG CDR writer emitting encapsulation header + naturally aligned payload.
pub struct CdrWriter {
    encap: [u8; 4],
    payload: Vec<u8>,
    endian: Endian,
}

impl CdrWriter {
    pub fn new_le() -> Self {
        Self {
            encap: CDR_ENCAP_LE,
            payload: Vec::with_capacity(256),
            endian: Endian::Little,
        }
    }

    pub fn new_be() -> Self {
        Self {
            encap: CDR_ENCAP_BE,
            payload: Vec::with_capacity(256),
            endian: Endian::Big,
        }
    }

    #[inline]
    pub fn align(&mut self, alignment: usize) {
        let rem = self.payload.len() % alignment;
        if rem != 0 {
            let pad = alignment - rem;
            self.payload.resize(self.payload.len() + pad, 0);
        }
    }

    pub fn write_u8(&mut self, v: u8) {
        self.payload.push(v);
    }

    pub fn write_i8(&mut self, v: i8) {
        self.payload.push(v as u8);
    }

    pub fn write_bool(&mut self, v: bool) {
        self.payload.push(if v { 1 } else { 0 });
    }

    pub fn write_i16(&mut self, v: i16) {
        self.align(2);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_u16(&mut self, v: u16) {
        self.align(2);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_i32(&mut self, v: i32) {
        self.align(4);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_u32(&mut self, v: u32) {
        self.align(4);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_i64(&mut self, v: i64) {
        self.align(8);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_u64(&mut self, v: u64) {
        self.align(8);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_f32(&mut self, v: f32) {
        self.align(4);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_f64(&mut self, v: f64) {
        self.align(8);
        match self.endian {
            Endian::Little => self.payload.extend_from_slice(&v.to_le_bytes()),
            Endian::Big => self.payload.extend_from_slice(&v.to_be_bytes()),
        }
    }

    pub fn write_string(&mut self, s: &str) {
        self.write_u32((s.len() + 1) as u32);
        self.payload.extend_from_slice(s.as_bytes());
        self.payload.push(0);
    }

    pub fn write_wstring(&mut self, s: &str) {
        let units: Vec<u16> = s.encode_utf16().collect();
        self.write_u32((units.len() * 2) as u32);
        for u in units {
            match self.endian {
                Endian::Little => self.payload.extend_from_slice(&u.to_le_bytes()),
                Endian::Big => self.payload.extend_from_slice(&u.to_be_bytes()),
            }
        }
    }

    pub fn write_bytes_seq(&mut self, data: &[u8]) {
        self.write_u32(data.len() as u32);
        self.payload.extend_from_slice(data);
    }

    pub fn write_ros_header(&mut self, sec: i32, nanosec: u32, frame_id: &str) {
        self.write_i32(sec);
        self.write_u32(nanosec);
        self.write_string(frame_id);
    }

    pub fn finish(self) -> Vec<u8> {
        let mut out = Vec::with_capacity(4 + self.payload.len());
        out.extend_from_slice(&self.encap);
        out.extend_from_slice(&self.payload);
        out
    }
}

// ---------------------------------------------------------------------------
// ROS 2 Standard Message Decoders & Encoders
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct PointField {
    name: String,
    offset: usize,
    datatype: u8,
    _count: u32,
}

fn read_point_scalar(buf: &[u8], off: usize, datatype: u8, big_endian: bool) -> Option<f32> {
    let f = match datatype {
        1 => *buf.get(off)? as i8 as f32,
        2 => *buf.get(off)? as f32,
        3 => {
            let s = buf.get(off..off + 2)?;
            (if big_endian {
                i16::from_be_bytes([s[0], s[1]])
            } else {
                i16::from_le_bytes([s[0], s[1]])
            }) as f32
        }
        4 => {
            let s = buf.get(off..off + 2)?;
            (if big_endian {
                u16::from_be_bytes([s[0], s[1]])
            } else {
                u16::from_le_bytes([s[0], s[1]])
            }) as f32
        }
        5 => {
            let s = buf.get(off..off + 4)?;
            (if big_endian {
                i32::from_be_bytes([s[0], s[1], s[2], s[3]])
            } else {
                i32::from_le_bytes([s[0], s[1], s[2], s[3]])
            }) as f32
        }
        6 => {
            let s = buf.get(off..off + 4)?;
            (if big_endian {
                u32::from_be_bytes([s[0], s[1], s[2], s[3]])
            } else {
                u32::from_le_bytes([s[0], s[1], s[2], s[3]])
            }) as f32
        }
        7 => {
            let s = buf.get(off..off + 4)?;
            if big_endian {
                f32::from_be_bytes([s[0], s[1], s[2], s[3]])
            } else {
                f32::from_le_bytes([s[0], s[1], s[2], s[3]])
            }
        }
        8 => {
            let s = buf.get(off..off + 8)?;
            let arr = [s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]];
            (if big_endian {
                f64::from_be_bytes(arr)
            } else {
                f64::from_le_bytes(arr)
            }) as f32
        }
        _ => return None,
    };
    Some(f)
}

/// Decodes a ROS 2 CDR `sensor_msgs/msg/PointCloud2` into `Vec<[x, y, z, intensity]>`.
pub fn decode_pointcloud2_cdr(bytes: &[u8]) -> Result<Vec<[f32; 4]>, String> {
    let mut r = CdrReader::new(bytes)?;
    let _hdr = r.read_ros_header()?;
    let height = r.read_u32()? as usize;
    let width = r.read_u32()? as usize;
    let field_count = r.read_u32()? as usize;
    if field_count > 64 {
        return Err(format!("PointCloud2 unreasonable field count {field_count}"));
    }
    let mut fields = Vec::with_capacity(field_count);
    for _ in 0..field_count {
        let name = r.read_string()?.to_ascii_lowercase();
        let offset = r.read_u32()? as usize;
        let datatype = r.read_u8()?;
        let count = r.read_u32()?;
        fields.push(PointField {
            name,
            offset,
            datatype,
            _count: count,
        });
    }
    let is_bigendian = r.read_bool()?;
    let point_step = r.read_u32()? as usize;
    let _row_step = r.read_u32()?;
    let data = r.read_bytes_seq()?;
    let _is_dense = r.read_bool().unwrap_or(true);

    let fx = fields
        .iter()
        .find(|f| f.name == "x")
        .ok_or_else(|| "PointCloud2 missing 'x' field".to_string())?;
    let fy = fields
        .iter()
        .find(|f| f.name == "y")
        .ok_or_else(|| "PointCloud2 missing 'y' field".to_string())?;
    let fz = fields
        .iter()
        .find(|f| f.name == "z")
        .ok_or_else(|| "PointCloud2 missing 'z' field".to_string())?;
    let fi = fields
        .iter()
        .find(|f| f.name == "intensity" || f.name == "i" || f.name == "reflectance");

    if point_step == 0 {
        return Err("PointCloud2 point_step is 0".to_string());
    }
    let n_pts = (width.saturating_mul(height)).min(data.len() / point_step);
    let mut pts = Vec::with_capacity(n_pts);
    let mut max_i = 0.0f32;
    for idx in 0..n_pts {
        let base = idx * point_step;
        let Some(x) = read_point_scalar(&data, base + fx.offset, fx.datatype, is_bigendian) else {
            continue;
        };
        let Some(y) = read_point_scalar(&data, base + fy.offset, fy.datatype, is_bigendian) else {
            continue;
        };
        let Some(z) = read_point_scalar(&data, base + fz.offset, fz.datatype, is_bigendian) else {
            continue;
        };
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            continue;
        }
        let inten = fi
            .and_then(|f| read_point_scalar(&data, base + f.offset, f.datatype, is_bigendian))
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.65);
        if inten > max_i {
            max_i = inten;
        }
        pts.push([x, y, z, inten]);
    }
    if max_i > 1.0 {
        let inv = 1.0 / max_i;
        for p in &mut pts {
            p[3] = (p[3] * inv).clamp(0.0, 1.0);
        }
    }
    Ok(pts)
}

/// Encodes `points` as a ROS 2 CDR `sensor_msgs/msg/PointCloud2` (4×f32 fields: `x, y, z, intensity`).
pub fn encode_pointcloud2_cdr(
    frame_id: &str,
    sec: i32,
    nanosec: u32,
    points: &[[f32; 4]],
) -> Vec<u8> {
    encode_pointcloud2_cdr_with_endian(frame_id, sec, nanosec, points, Endian::Little)
}

pub fn encode_pointcloud2_cdr_with_endian(
    frame_id: &str,
    sec: i32,
    nanosec: u32,
    points: &[[f32; 4]],
    endian: Endian,
) -> Vec<u8> {
    let mut w = match endian {
        Endian::Little => CdrWriter::new_le(),
        Endian::Big => CdrWriter::new_be(),
    };
    w.write_ros_header(sec, nanosec, frame_id);
    w.write_u32(1); // height
    w.write_u32(points.len() as u32); // width
    w.write_u32(4); // fields.len()
    for (name, offset) in [("x", 0u32), ("y", 4), ("z", 8), ("intensity", 12)] {
        w.write_string(name);
        w.write_u32(offset);
        w.write_u8(7); // FLOAT32
        w.write_u32(1);
    }
    let is_be = endian == Endian::Big;
    w.write_bool(is_be);
    w.write_u32(16); // point_step
    w.write_u32((points.len() * 16) as u32); // row_step
    let mut raw = Vec::with_capacity(points.len() * 16);
    for p in points {
        for &v in p {
            if is_be {
                raw.extend_from_slice(&v.to_be_bytes());
            } else {
                raw.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    w.write_bytes_seq(&raw);
    w.write_bool(true); // is_dense
    w.finish()
}

/// Decodes a ROS 2 CDR `sensor_msgs/msg/LaserScan` into 3D Cartesian `Vec<[x, y, z, intensity]>`.
pub fn decode_laserscan_cdr(bytes: &[u8]) -> Result<Vec<[f32; 4]>, String> {
    let mut r = CdrReader::new(bytes)?;
    let _hdr = r.read_ros_header()?;
    let angle_min = r.read_f32()?;
    let _angle_max = r.read_f32()?;
    let angle_increment = r.read_f32()?;
    let _time_increment = r.read_f32()?;
    let _scan_time = r.read_f32()?;
    let range_min = r.read_f32()?;
    let range_max = r.read_f32()?;
    let ranges = r.read_f32_seq()?;
    let intensities = r.read_f32_seq().unwrap_or_default();

    let mut pts = Vec::with_capacity(ranges.len());
    let mut max_i = 0.0f32;
    for (idx, &rng) in ranges.iter().enumerate() {
        if !rng.is_finite() || rng < range_min || rng > range_max {
            continue;
        }
        let ang = angle_min + (idx as f32) * angle_increment;
        let inten = intensities
            .get(idx)
            .copied()
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.65);
        if inten > max_i {
            max_i = inten;
        }
        pts.push([rng * ang.cos(), rng * ang.sin(), 0.0, inten]);
    }
    if max_i > 1.0 {
        let inv = 1.0 / max_i;
        for p in &mut pts {
            p[3] = (p[3] * inv).clamp(0.0, 1.0);
        }
    }
    Ok(pts)
}

/// Encodes a ROS 2 CDR `sensor_msgs/msg/LaserScan`.
#[allow(clippy::too_many_arguments)]
pub fn encode_laserscan_cdr(
    frame_id: &str,
    sec: i32,
    nanosec: u32,
    angle_min: f32,
    angle_max: f32,
    angle_increment: f32,
    range_min: f32,
    range_max: f32,
    ranges: &[f32],
    intensities: &[f32],
) -> Vec<u8> {
    let mut w = CdrWriter::new_le();
    w.write_ros_header(sec, nanosec, frame_id);
    w.write_f32(angle_min);
    w.write_f32(angle_max);
    w.write_f32(angle_increment);
    w.write_f32(0.0);
    w.write_f32(0.05);
    w.write_f32(range_min);
    w.write_f32(range_max);
    w.write_u32(ranges.len() as u32);
    for &r in ranges {
        w.write_f32(r);
    }
    w.write_u32(intensities.len() as u32);
    for &i in intensities {
        w.write_f32(i);
    }
    w.finish()
}

/// Decodes a ROS 2 CDR `tf2_msgs/msg/TFMessage` into `TfBatchPayload`.
pub fn decode_tf_message_cdr(bytes: &[u8]) -> Result<TfBatchPayload, String> {
    let mut r = CdrReader::new(bytes)?;
    let count = r.read_u32()? as usize;
    if count > 4096 {
        return Err(format!("TFMessage transform count {count} exceeds limit"));
    }
    let mut transforms = Vec::with_capacity(count);
    for _ in 0..count {
        let (_sec, _nsec, parent) = r.read_ros_header()?;
        let child = r.read_string()?;
        let tx = r.read_f64()?;
        let ty = r.read_f64()?;
        let tz = r.read_f64()?;
        let qx = r.read_f64()?;
        let qy = r.read_f64()?;
        let qz = r.read_f64()?;
        let qw = r.read_f64()?;
        transforms.push(TfTransformWire {
            parent,
            child,
            t: [tx, ty, tz],
            q: [qx, qy, qz, qw],
        });
    }
    Ok(TfBatchPayload { transforms })
}

/// Encodes `TfBatchPayload` as a ROS 2 CDR `tf2_msgs/msg/TFMessage`.
pub fn encode_tf_message_cdr(sec: i32, nanosec: u32, payload: &TfBatchPayload) -> Vec<u8> {
    let mut w = CdrWriter::new_le();
    w.write_u32(payload.transforms.len() as u32);
    for tf in &payload.transforms {
        w.write_ros_header(sec, nanosec, &tf.parent);
        w.write_string(&tf.child);
        w.write_f64(tf.t[0]);
        w.write_f64(tf.t[1]);
        w.write_f64(tf.t[2]);
        w.write_f64(tf.q[0]);
        w.write_f64(tf.q[1]);
        w.write_f64(tf.q[2]);
        w.write_f64(tf.q[3]);
    }
    w.finish()
}

/// Decodes a ROS 2 CDR `nav_msgs/msg/Odometry` into `(x, y, z, yaw, vx, vy, wz)`.
pub fn decode_odometry_cdr(bytes: &[u8]) -> Result<(f64, f64, f64, f64, f64, f64, f64), String> {
    let mut r = CdrReader::new(bytes)?;
    let _hdr = r.read_ros_header()?;
    let _child_frame = r.read_string()?;
    let x = r.read_f64()?;
    let y = r.read_f64()?;
    let z = r.read_f64()?;
    let qx = r.read_f64()?;
    let qy = r.read_f64()?;
    let qz = r.read_f64()?;
    let qw = r.read_f64()?;
    for _ in 0..36 {
        let _ = r.read_f64()?;
    }
    let vx = r.read_f64()?;
    let vy = r.read_f64()?;
    let _vz = r.read_f64()?;
    let _wx = r.read_f64()?;
    let _wy = r.read_f64()?;
    let wz = r.read_f64()?;
    // Remaining 36 twist covariance floats may be present; ignore trailing bytes gracefully
    let (yaw, _, _) = quat_to_euler_zyx([qx, qy, qz, qw]);
    Ok((x, y, z, yaw, vx, vy, wz))
}

/// Encodes a ROS 2 CDR `nav_msgs/msg/Odometry`.
#[allow(clippy::too_many_arguments)]
pub fn encode_odometry_cdr(
    frame_id: &str,
    child_frame_id: &str,
    sec: i32,
    nanosec: u32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    vx: f64,
    vy: f64,
    wz: f64,
) -> Vec<u8> {
    let mut w = CdrWriter::new_le();
    w.write_ros_header(sec, nanosec, frame_id);
    w.write_string(child_frame_id);
    let q = euler_zyx_to_quat(yaw, 0.0, 0.0);
    w.write_f64(x);
    w.write_f64(y);
    w.write_f64(z);
    w.write_f64(q[0]);
    w.write_f64(q[1]);
    w.write_f64(q[2]);
    w.write_f64(q[3]);
    for _ in 0..36 {
        w.write_f64(0.0);
    }
    w.write_f64(vx);
    w.write_f64(vy);
    w.write_f64(0.0);
    w.write_f64(0.0);
    w.write_f64(0.0);
    w.write_f64(wz);
    for _ in 0..36 {
        w.write_f64(0.0);
    }
    w.finish()
}

/// Decodes a ROS 2 CDR `sensor_msgs/msg/JointState` into `JointStatesPayload`.
pub fn decode_joint_state_cdr(bytes: &[u8]) -> Result<JointStatesPayload, String> {
    let mut r = CdrReader::new(bytes)?;
    let (_sec, _nsec, frame_id) = r.read_ros_header()?;
    let names = r.read_string_seq()?;
    let pos_f64 = r.read_f64_seq()?;
    let vel_f64 = r.read_f64_seq().unwrap_or_default();
    let eff_f64 = r.read_f64_seq().unwrap_or_default();

    let n = names.len();
    let positions: Vec<f32> = (0..n)
        .map(|i| pos_f64.get(i).copied().unwrap_or(0.0) as f32)
        .collect();
    let velocities: Vec<f32> = (0..n)
        .map(|i| vel_f64.get(i).copied().unwrap_or(0.0) as f32)
        .collect();
    let efforts: Vec<f32> = (0..n)
        .map(|i| eff_f64.get(i).copied().unwrap_or(0.0) as f32)
        .collect();

    Ok(JointStatesPayload {
        robot_id: if frame_id.is_empty() {
            "ros2_robot".to_string()
        } else {
            frame_id
        },
        names,
        positions,
        velocities,
        efforts,
        ee_target: [0.0, 0.0, 0.0],
        nav_goal: None,
    })
}

/// Encodes `JointStatesPayload` as a ROS 2 CDR `sensor_msgs/msg/JointState`.
pub fn encode_joint_state_cdr(sec: i32, nanosec: u32, payload: &JointStatesPayload) -> Vec<u8> {
    let mut w = CdrWriter::new_le();
    w.write_ros_header(sec, nanosec, &payload.robot_id);
    w.write_u32(payload.names.len() as u32);
    for name in &payload.names {
        w.write_string(name);
    }
    w.write_u32(payload.positions.len() as u32);
    for &p in &payload.positions {
        w.write_f64(p as f64);
    }
    w.write_u32(payload.velocities.len() as u32);
    for &v in &payload.velocities {
        w.write_f64(v as f64);
    }
    w.write_u32(payload.efforts.len() as u32);
    for &e in &payload.efforts {
        w.write_f64(e as f64);
    }
    w.finish()
}

/// Decodes a ROS 2 CDR `sensor_msgs/msg/CompressedImage` into `(format, bytes)`.
pub fn decode_compressed_image_cdr(bytes: &[u8]) -> Result<(String, Vec<u8>), String> {
    let mut r = CdrReader::new(bytes)?;
    let _hdr = r.read_ros_header()?;
    let format = r.read_string()?;
    let data = r.read_bytes_seq()?;
    Ok((format, data))
}

/// Encodes a ROS 2 CDR `sensor_msgs/msg/CompressedImage`.
pub fn encode_compressed_image_cdr(
    frame_id: &str,
    sec: i32,
    nanosec: u32,
    format: &str,
    data: &[u8],
) -> Vec<u8> {
    let mut w = CdrWriter::new_le();
    w.write_ros_header(sec, nanosec, frame_id);
    w.write_string(format);
    w.write_bytes_seq(data);
    w.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrips_all_six_ros2_cdr_messages_le_and_be() {
        // 1. PointCloud2 (both LE and BE!)
        let pts = vec![[1.25f32, -2.5, 0.75, 0.9], [4.0, 3.0, 1.5, 0.4]];
        let pc_le = encode_pointcloud2_cdr("lidar_link", 1700000000, 123_000, &pts);
        assert_eq!(&pc_le[..4], &CDR_ENCAP_LE);
        let dec_le = decode_pointcloud2_cdr(&pc_le).expect("decode pc2 LE");
        assert_eq!(dec_le, pts);

        let pc_be =
            encode_pointcloud2_cdr_with_endian("lidar_link", 1700000000, 123_000, &pts, Endian::Big);
        assert_eq!(&pc_be[..4], &CDR_ENCAP_BE);
        let dec_be = decode_pointcloud2_cdr(&pc_be).expect("decode pc2 BE");
        assert_eq!(dec_be, pts);

        // 2. LaserScan
        let scan_cdr = encode_laserscan_cdr(
            "laser",
            10,
            500,
            0.0,
            std::f32::consts::FRAC_PI_2,
            std::f32::consts::FRAC_PI_2,
            0.1,
            30.0,
            &[2.0, 3.0, f32::INFINITY],
            &[0.8, 0.5, 0.0],
        );
        let scan_pts = decode_laserscan_cdr(&scan_cdr).expect("decode LaserScan");
        assert_eq!(scan_pts.len(), 2);
        assert!((scan_pts[0][0] - 2.0).abs() < 1e-5);
        assert!(scan_pts[0][1].abs() < 1e-5);
        assert!(scan_pts[1][0].abs() < 1e-5);
        assert!((scan_pts[1][1] - 3.0).abs() < 1e-5);

        // 3. TFMessage (checks 8-byte alignment after odd-length strings!)
        let tf = TfBatchPayload {
            transforms: vec![
                TfTransformWire {
                    parent: "map".to_string(),
                    child: "base_link".to_string(),
                    t: [1.5, -2.25, 0.35],
                    q: [0.0, 0.0, 0.3826834, 0.9238795],
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "lidar".to_string(),
                    t: [0.0, 0.0, 0.85],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
            ],
        };
        let tf_cdr = encode_tf_message_cdr(100, 200, &tf);
        let tf_dec = decode_tf_message_cdr(&tf_cdr).expect("decode TFMessage");
        assert_eq!(tf_dec, tf);

        // 4. Odometry
        let odom_cdr =
            encode_odometry_cdr("odom", "base_link", 42, 0, 3.2, -1.4, 0.1, 0.75, 1.2, 0.0, 0.25);
        let (x, y, z, yaw, vx, vy, wz) = decode_odometry_cdr(&odom_cdr).expect("decode Odometry");
        assert!((x - 3.2).abs() < 1e-9);
        assert!((y + 1.4).abs() < 1e-9);
        assert!((z - 0.1).abs() < 1e-9);
        assert!((yaw - 0.75).abs() < 1e-6);
        assert!((vx - 1.2).abs() < 1e-9);
        assert!(vy.abs() < 1e-9);
        assert!((wz - 0.25).abs() < 1e-9);

        // 5. JointState
        let js = JointStatesPayload {
            robot_id: "so101_arm".to_string(),
            names: vec!["shoulder_pan".into(), "elbow_flex".into(), "gripper".into()],
            positions: vec![0.4, -0.8, 0.5],
            velocities: vec![0.1, -0.2, 0.0],
            efforts: vec![1.2, 2.4, 0.3],
            ee_target: [0.0, 0.0, 0.0],
            nav_goal: None,
        };
        let js_cdr = encode_joint_state_cdr(55, 0, &js);
        let js_dec = decode_joint_state_cdr(&js_cdr).expect("decode JointState");
        assert_eq!(js_dec, js);

        // 6. CompressedImage
        let fake_jpg = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x11, 0x22, 0xFF, 0xD9];
        let img_cdr = encode_compressed_image_cdr("cam_front", 77, 88, "jpeg", &fake_jpg);
        let (fmt, data) = decode_compressed_image_cdr(&img_cdr).expect("decode CompressedImage");
        assert_eq!(fmt, "jpeg");
        assert_eq!(data, fake_jpg);
    }
}
