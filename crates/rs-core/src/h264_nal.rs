//! Zero-transcode H.264 / H.265 NAL unit parser, AVCC-to-Annex-B converter, and per-camera
//! SPS/PPS cache for late-joining browser WebCodecs decoders.

use serde::{Deserialize, Serialize};

use crate::wire::{video_codec_byte, VIDEO_CODEC_H264_ANNEXB};

const ANNEXB_START_4: [u8; 4] = [0x00, 0x00, 0x00, 0x01];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum H264NalKind {
    NonIdrSlice,
    IdrSlice,
    Sei,
    Sps,
    Pps,
    Aud,
    Other(u8),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct H264AccessUnitInfo {
    pub nal_types: Vec<u8>,
    pub has_sps: bool,
    pub has_pps: bool,
    pub has_idr: bool,
    pub has_non_idr: bool,
    pub has_sei: bool,
    pub has_aud: bool,
    pub is_keyframe: bool,
    pub avc_profile: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum H265NalKind {
    Trail,
    Idr,
    Vps,
    Sps,
    Pps,
    Other(u8),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct H265AccessUnitInfo {
    pub nal_types: Vec<u8>,
    pub has_vps: bool,
    pub has_sps: bool,
    pub has_pps: bool,
    pub has_idr: bool,
    pub has_trail: bool,
    pub is_keyframe: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreparedVideoUnit {
    pub data: Vec<u8>,
    pub is_keyframe: bool,
    pub codec_byte: u8,
    pub avc_profile: Option<String>,
    pub prepended_sps_pps: bool,
}

/// Per-camera passthrough state tracking SPS/PPS parameter sets and keyframe/delta telemetry.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct VideoPassthroughState {
    pub sps_bytes: Option<Vec<u8>>,
    pub pps_bytes: Option<Vec<u8>>,
    pub avc_profile: Option<String>,
    pub idr_frames: u64,
    pub delta_frames: u64,
    pub bytes_in: u64,
}

impl VideoPassthroughState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Ingests an Annex-B H.264 access unit, updates cached SPS/PPS & WebCodecs profile,
    /// and prepends cached `00 00 00 01 + SPS + 00 00 00 01 + PPS` if an IDR arrives bare.
    pub fn ingest_annexb(&mut self, raw: &[u8]) -> Result<PreparedVideoUnit, String> {
        let nals = split_annexb_nals(raw);
        if nals.is_empty() {
            return Err("no Annex-B NAL units found in H.264 access unit".to_string());
        }

        let mut has_sps = false;
        let mut has_pps = false;
        let mut has_idr = false;

        for nal in &nals {
            if nal.is_empty() {
                continue;
            }
            match classify_h264_nal(nal[0]) {
                H264NalKind::Sps => {
                    has_sps = true;
                    self.sps_bytes = Some(nal.to_vec());
                    if let Some(prof) = extract_avc_profile_from_sps(nal) {
                        self.avc_profile = Some(prof);
                    }
                }
                H264NalKind::Pps => {
                    has_pps = true;
                    self.pps_bytes = Some(nal.to_vec());
                }
                H264NalKind::IdrSlice => {
                    has_idr = true;
                }
                _ => {}
            }
        }

        let is_keyframe = has_idr;
        self.bytes_in = self.bytes_in.saturating_add(raw.len() as u64);
        if is_keyframe {
            self.idr_frames += 1;
        } else {
            self.delta_frames += 1;
        }

        let mut prepended_sps_pps = false;
        let data = if is_keyframe && (!has_sps || !has_pps) {
            let need_sps = !has_sps && self.sps_bytes.is_some();
            let need_pps = !has_pps && self.pps_bytes.is_some();
            if need_sps || need_pps {
                prepended_sps_pps = true;
                let extra = self.sps_bytes.as_ref().map_or(0, |v| v.len() + 4)
                    + self.pps_bytes.as_ref().map_or(0, |v| v.len() + 4);
                let mut out = Vec::with_capacity(extra + raw.len());
                if need_sps {
                    if let Some(sps) = &self.sps_bytes {
                        out.extend_from_slice(&ANNEXB_START_4);
                        out.extend_from_slice(sps);
                    }
                }
                if need_pps {
                    if let Some(pps) = &self.pps_bytes {
                        out.extend_from_slice(&ANNEXB_START_4);
                        out.extend_from_slice(pps);
                    }
                }
                out.extend_from_slice(raw);
                out
            } else {
                raw.to_vec()
            }
        } else {
            raw.to_vec()
        };

        Ok(PreparedVideoUnit {
            data,
            is_keyframe,
            codec_byte: video_codec_byte(VIDEO_CODEC_H264_ANNEXB, is_keyframe),
            avc_profile: self.avc_profile.clone(),
            prepended_sps_pps,
        })
    }
}

/// Finds the next Annex-B start code (`00 00 00 01` or `00 00 01`) at or after `from`,
/// returning `(start_code_offset, start_code_len)`.
fn find_next_start_code(data: &[u8], from: usize) -> Option<(usize, usize)> {
    let mut i = from;
    while i + 3 <= data.len() {
        if data[i] == 0x00 && data[i + 1] == 0x00 {
            if i + 4 <= data.len() && data[i + 2] == 0x00 && data[i + 3] == 0x01 {
                return Some((i, 4));
            }
            if data[i + 2] == 0x01 {
                return Some((i, 3));
            }
        }
        i += 1;
    }
    None
}

/// Splits an Annex-B bitstream (`00 00 01` and/or `00 00 00 01`) into raw NAL unit slices
/// (without start codes).
pub fn split_annexb_nals(data: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    let Some((mut sc_pos, mut sc_len)) = find_next_start_code(data, 0) else {
        return out;
    };
    loop {
        let nal_start = sc_pos + sc_len;
        if let Some((next_pos, next_len)) = find_next_start_code(data, nal_start) {
            if nal_start < next_pos {
                out.push(&data[nal_start..next_pos]);
            }
            sc_pos = next_pos;
            sc_len = next_len;
        } else {
            if nal_start < data.len() {
                out.push(&data[nal_start..]);
            }
            break;
        }
    }
    out
}

/// Converts an AVCC/HVCC 4-byte big-endian length-prefixed buffer into Annex-B (`00 00 00 01`).
pub fn avcc_to_annexb(avcc: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(avcc.len());
    let mut pos = 0usize;
    while pos < avcc.len() {
        if pos + 4 > avcc.len() {
            return Err(format!(
                "truncated AVCC 4-byte length prefix at offset {pos} (len {})",
                avcc.len()
            ));
        }
        let nal_len =
            u32::from_be_bytes([avcc[pos], avcc[pos + 1], avcc[pos + 2], avcc[pos + 3]]) as usize;
        pos += 4;
        if pos + nal_len > avcc.len() {
            return Err(format!(
                "AVCC NAL length {nal_len} at offset {pos} exceeds buffer ({})",
                avcc.len()
            ));
        }
        if nal_len > 0 {
            out.extend_from_slice(&ANNEXB_START_4);
            out.extend_from_slice(&avcc[pos..pos + nal_len]);
        }
        pos += nal_len;
    }
    Ok(out)
}

#[inline]
pub fn classify_h264_nal(nal_header: u8) -> H264NalKind {
    match nal_header & 0x1F {
        1 => H264NalKind::NonIdrSlice,
        5 => H264NalKind::IdrSlice,
        6 => H264NalKind::Sei,
        7 => H264NalKind::Sps,
        8 => H264NalKind::Pps,
        9 => H264NalKind::Aud,
        other => H264NalKind::Other(other),
    }
}

/// Extracts WebCodecs `avc1.XXYYZZ` profile string directly from an H.264 SPS NAL (`[1..4]`).
pub fn extract_avc_profile_from_sps(sps_nal: &[u8]) -> Option<String> {
    if sps_nal.len() < 4 || (sps_nal[0] & 0x1F) != 7 {
        return None;
    }
    Some(format!(
        "avc1.{:02x}{:02x}{:02x}",
        sps_nal[1], sps_nal[2], sps_nal[3]
    ))
}

/// Inspects an H.264 Annex-B access unit, classifying NAL types and extracting WebCodecs profile.
pub fn inspect_h264_annexb(data: &[u8]) -> H264AccessUnitInfo {
    let mut info = H264AccessUnitInfo {
        nal_types: Vec::new(),
        has_sps: false,
        has_pps: false,
        has_idr: false,
        has_non_idr: false,
        has_sei: false,
        has_aud: false,
        is_keyframe: false,
        avc_profile: None,
    };
    for nal in split_annexb_nals(data) {
        if nal.is_empty() {
            continue;
        }
        let nal_type = nal[0] & 0x1F;
        info.nal_types.push(nal_type);
        match classify_h264_nal(nal[0]) {
            H264NalKind::Sps => {
                info.has_sps = true;
                if info.avc_profile.is_none() {
                    info.avc_profile = extract_avc_profile_from_sps(nal);
                }
            }
            H264NalKind::Pps => info.has_pps = true,
            H264NalKind::IdrSlice => info.has_idr = true,
            H264NalKind::NonIdrSlice => info.has_non_idr = true,
            H264NalKind::Sei => info.has_sei = true,
            H264NalKind::Aud => info.has_aud = true,
            H264NalKind::Other(_) => {}
        }
    }
    info.is_keyframe = info.has_idr;
    info
}

#[inline]
pub fn classify_h265_nal(nal_header_byte0: u8) -> H265NalKind {
    match (nal_header_byte0 >> 1) & 0x3F {
        0 | 1 => H265NalKind::Trail,
        19 | 20 => H265NalKind::Idr,
        32 => H265NalKind::Vps,
        33 => H265NalKind::Sps,
        34 => H265NalKind::Pps,
        other => H265NalKind::Other(other),
    }
}

/// Inspects an H.265/HEVC Annex-B access unit (VPS=32, SPS=33, PPS=34, IDR=19/20, TRAIL=0/1).
pub fn inspect_h265_annexb(data: &[u8]) -> H265AccessUnitInfo {
    let mut info = H265AccessUnitInfo {
        nal_types: Vec::new(),
        has_vps: false,
        has_sps: false,
        has_pps: false,
        has_idr: false,
        has_trail: false,
        is_keyframe: false,
    };
    for nal in split_annexb_nals(data) {
        if nal.len() < 2 {
            continue;
        }
        let nal_type = (nal[0] >> 1) & 0x3F;
        info.nal_types.push(nal_type);
        match classify_h265_nal(nal[0]) {
            H265NalKind::Vps => info.has_vps = true,
            H265NalKind::Sps => info.has_sps = true,
            H265NalKind::Pps => info.has_pps = true,
            H265NalKind::Idr => info.has_idr = true,
            H265NalKind::Trail => info.has_trail = true,
            H265NalKind::Other(_) => {}
        }
    }
    info.is_keyframe = info.has_idr;
    info
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::h264::encode_rgb24_to_h264_annexb;
    use crate::wire::{decode_video_codec_byte, VIDEO_FLAG_DELTA_FRAME};

    #[test]
    fn splits_mixed_3_and_4_byte_annexb_and_converts_avcc() {
        let mut annexb = Vec::new();
        annexb.extend_from_slice(&[0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1E]);
        annexb.extend_from_slice(&[0x00, 0x00, 0x00, 0x01, 0x68, 0xCE, 0x38, 0x80]);
        annexb.extend_from_slice(&[0x00, 0x00, 0x01, 0x65, 0x88, 0x84]);

        let nals = split_annexb_nals(&annexb);
        assert_eq!(nals.len(), 3);
        assert_eq!(nals[0], &[0x67, 0x42, 0x00, 0x1E]);
        assert_eq!(nals[1], &[0x68, 0xCE, 0x38, 0x80]);
        assert_eq!(nals[2], &[0x65, 0x88, 0x84]);

        let mut avcc = Vec::new();
        for nal in &nals {
            avcc.extend_from_slice(&(nal.len() as u32).to_be_bytes());
            avcc.extend_from_slice(nal);
        }
        let converted = avcc_to_annexb(&avcc).expect("avcc to annexb");
        assert_eq!(split_annexb_nals(&converted), nals);
        assert!(avcc_to_annexb(&[0, 0, 0, 10, 0x65]).is_err());
    }

    #[test]
    fn extracts_avc_profile_from_encoder_and_prepends_sps_pps_on_bare_idr() {
        let rgb = vec![120u8; 32 * 32 * 3];
        let encoded_idr = encode_rgb24_to_h264_annexb(&rgb, 32, 32);

        let info = inspect_h264_annexb(&encoded_idr);
        assert!(info.has_sps && info.has_pps && info.has_idr && info.is_keyframe);
        assert_eq!(info.avc_profile.as_deref(), Some("avc1.42001e"));
        assert_eq!(info.nal_types, vec![7, 8, 5]);

        let mut state = VideoPassthroughState::new();
        let u1 = state.ingest_annexb(&encoded_idr).expect("ingest full idr");
        assert!(u1.is_keyframe);
        assert!(!u1.prepended_sps_pps);
        assert_eq!(u1.avc_profile.as_deref(), Some("avc1.42001e"));
        assert_eq!(decode_video_codec_byte(u1.codec_byte), (VIDEO_CODEC_H264_ANNEXB, true));

        // Non-IDR P-frame
        let p_frame = [0x00, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x01, 0x02];
        let p_info = inspect_h264_annexb(&p_frame);
        assert!(p_info.has_non_idr && !p_info.is_keyframe);
        let u2 = state.ingest_annexb(&p_frame).expect("ingest p-frame");
        assert!(!u2.is_keyframe);
        assert_eq!(u2.codec_byte, VIDEO_CODEC_H264_ANNEXB | VIDEO_FLAG_DELTA_FRAME);
        assert_eq!(decode_video_codec_byte(u2.codec_byte), (VIDEO_CODEC_H264_ANNEXB, false));

        // Bare IDR without SPS/PPS -> must prepend cached SPS + PPS automatically
        let bare_idr = [0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21];
        let u3 = state.ingest_annexb(&bare_idr).expect("ingest bare idr");
        assert!(u3.is_keyframe);
        assert!(u3.prepended_sps_pps);
        let u3_info = inspect_h264_annexb(&u3.data);
        assert_eq!(u3_info.nal_types, vec![7, 8, 5]);
        assert_eq!(u3_info.avc_profile.as_deref(), Some("avc1.42001e"));
        assert_eq!(state.idr_frames, 2);
        assert_eq!(state.delta_frames, 1);
    }

    #[test]
    fn inspects_h265_vps_sps_pps_idr_and_trail() {
        // HEVC header byte0 = (nal_unit_type << 1), byte1 = 0x01 (nuh_temporal_id_plus1=1)
        let mut hevc_key = Vec::new();
        for nal_ty in [32u8, 33, 34, 19] {
            hevc_key.extend_from_slice(&ANNEXB_START_4);
            hevc_key.push(nal_ty << 1);
            hevc_key.push(0x01);
            hevc_key.push(0xAA);
        }
        let info = inspect_h265_annexb(&hevc_key);
        assert!(info.has_vps && info.has_sps && info.has_pps && info.has_idr && info.is_keyframe);
        assert_eq!(info.nal_types, vec![32, 33, 34, 19]);

        let hevc_trail = [0x00, 0x00, 0x01, 1u8 << 1, 0x01, 0xBB];
        let trail_info = inspect_h265_annexb(&hevc_trail);
        assert!(trail_info.has_trail && !trail_info.is_keyframe);
    }
}
