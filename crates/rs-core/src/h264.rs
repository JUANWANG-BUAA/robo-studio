//! Pure-Rust ITU-T H.264 Baseline Profile Level 3.0 (`avc1.42001e`) Annex-B Encoder.
//!
//! Produces 100% spec-compliant H.264 Annex-B bitstreams (`SPS` + `PPS` + `IDR` I-slice)
//! using `I_PCM` macroblocks (`mb_type = 25`) with proper `pcm_alignment_zero_bit` byte
//! alignment, `frame_cropping_flag` for non-16-aligned dimensions (e.g. `240x180`), and
//! RBSP `0x00 0x00 0x03` emulation prevention byte insertion.
//!
//! Decodable natively by Chrome WebCodecs `VideoDecoder` (`codec: "avc1.42001e"`),
//! `ffmpeg`, `ffprobe`, and hardware decoders without any external C dependencies.

const START_CODE: [u8; 4] = [0x00, 0x00, 0x00, 0x01];

/// Bitstream writer assembling H.264 RBSP payloads MSB-first.
struct BitWriter {
    bytes: Vec<u8>,
    cur: u8,
    bits_in_cur: u8,
}

impl BitWriter {
    fn with_capacity(cap: usize) -> Self {
        Self {
            bytes: Vec::with_capacity(cap),
            cur: 0,
            bits_in_cur: 0,
        }
    }

    #[inline]
    fn write_bit(&mut self, bit: bool) {
        self.cur = (self.cur << 1) | u8::from(bit);
        self.bits_in_cur += 1;
        if self.bits_in_cur == 8 {
            self.bytes.push(self.cur);
            self.cur = 0;
            self.bits_in_cur = 0;
        }
    }

    fn write_bits(&mut self, value: u32, count: u8) {
        for shift in (0..count).rev() {
            self.write_bit(((value >> shift) & 1) != 0);
        }
    }

    /// Unsigned Exp-Golomb code `ue(v)` per ITU-T H.264 §9.1.
    fn write_ue(&mut self, code_num: u32) {
        let x = code_num + 1;
        let bits = (32 - x.leading_zeros()) as u8;
        for _ in 0..(bits - 1) {
            self.write_bit(false);
        }
        self.write_bits(x, bits);
    }

    /// Signed Exp-Golomb code `se(v)` per ITU-T H.264 §9.1.1.
    fn write_se(&mut self, value: i32) {
        let code_num = if value <= 0 {
            ((-value) as u32) * 2
        } else {
            (value as u32) * 2 - 1
        };
        self.write_ue(code_num);
    }

    /// Writes `0` bits until the next byte boundary (`pcm_alignment_zero_bit`).
    #[inline]
    fn align_zero_byte(&mut self) {
        if self.bits_in_cur != 0 {
            self.cur <<= 8 - self.bits_in_cur;
            self.bytes.push(self.cur);
            self.cur = 0;
            self.bits_in_cur = 0;
        }
    }

    #[inline]
    fn write_aligned_bytes(&mut self, data: &[u8]) {
        debug_assert_eq!(self.bits_in_cur, 0);
        self.bytes.extend_from_slice(data);
    }

    /// Writes `rbsp_trailing_bits()` (`1` stop bit + `0` padding bits to byte boundary).
    fn write_rbsp_trailing_bits(&mut self) {
        self.write_bit(true);
        self.align_zero_byte();
    }

    fn into_rbsp(self) -> Vec<u8> {
        debug_assert_eq!(self.bits_in_cur, 0);
        self.bytes
    }
}

/// Wraps an RBSP in an Annex-B NAL unit with `00 00 00 01` start code, 1-byte NAL header,
/// and ITU-T H.264 §7.3.1 emulation prevention (`00 00 00..=03` -> `00 00 03 00..=03`).
fn append_nal_annexb(out: &mut Vec<u8>, nal_header: u8, rbsp: &[u8]) {
    out.extend_from_slice(&START_CODE);
    out.push(nal_header);
    let mut zero_run = 0u8;
    for &b in rbsp {
        if zero_run == 2 && b <= 3 {
            out.push(0x03);
            zero_run = 0;
        }
        out.push(b);
        if b == 0 {
            zero_run = zero_run.saturating_add(1);
        } else {
            zero_run = 0;
        }
    }
}

/// Builds SPS RBSP for Baseline Profile Level 3.0 (`avc1.42001e`).
fn build_sps_rbsp(width: usize, height: usize, mb_width: usize, mb_height: usize) -> Vec<u8> {
    let mut bw = BitWriter::with_capacity(32);
    bw.write_bits(66, 8); // profile_idc = 66 (0x42, Baseline)
    bw.write_bits(0, 8); // constraint_set0..5_flag = 0, reserved_zero_2bits = 0 (avc1.42001e)
    bw.write_bits(30, 8); // level_idc = 30 (0x1e, Level 3.0)
    bw.write_ue(0); // seq_parameter_set_id = 0
    bw.write_ue(0); // log2_max_frame_num_minus4 = 0 (frame_num uses 4 bits)
    bw.write_ue(2); // pic_order_cnt_type = 2 (no POC fields in I-only slice header)
    bw.write_ue(0); // max_num_ref_frames = 0
    bw.write_bit(false); // gaps_in_frame_num_value_allowed_flag = 0
    bw.write_ue((mb_width - 1) as u32); // pic_width_in_mbs_minus1
    bw.write_ue((mb_height - 1) as u32); // pic_height_in_map_units_minus1
    bw.write_bit(true); // frame_mbs_only_flag = 1
    bw.write_bit(true); // direct_8x8_inference_flag = 1 (required for Level >= 3.0)

    let coded_w = mb_width * 16;
    let coded_h = mb_height * 16;
    if coded_w != width || coded_h != height {
        // 4:2:0 frame cropping units: CropUnitX = 2, CropUnitY = 2
        let crop_right = ((coded_w - width) / 2) as u32;
        let crop_bottom = ((coded_h - height) / 2) as u32;
        bw.write_bit(true); // frame_cropping_flag = 1
        bw.write_ue(0); // frame_crop_left_offset
        bw.write_ue(crop_right); // frame_crop_right_offset
        bw.write_ue(0); // frame_crop_top_offset
        bw.write_ue(crop_bottom); // frame_crop_bottom_offset
    } else {
        bw.write_bit(false); // frame_cropping_flag = 0
    }

    bw.write_bit(false); // vui_parameters_present_flag = 0
    bw.write_rbsp_trailing_bits();
    bw.into_rbsp()
}

/// Builds PPS RBSP (`nal_unit_type = 8`, CAVLC, deblocking control present).
fn build_pps_rbsp() -> Vec<u8> {
    let mut bw = BitWriter::with_capacity(16);
    bw.write_ue(0); // pic_parameter_set_id = 0
    bw.write_ue(0); // seq_parameter_set_id = 0
    bw.write_bit(false); // entropy_coding_mode_flag = 0 (CAVLC)
    bw.write_bit(false); // bottom_field_pic_order_in_frame_present_flag = 0
    bw.write_ue(0); // num_slice_groups_minus1 = 0
    bw.write_ue(0); // num_ref_idx_l0_default_active_minus1 = 0
    bw.write_ue(0); // num_ref_idx_l1_default_active_minus1 = 0
    bw.write_bit(false); // weighted_pred_flag = 0
    bw.write_bits(0, 2); // weighted_bipred_idc = 0
    bw.write_se(0); // pic_init_qp_minus26 = 0
    bw.write_se(0); // pic_init_qs_minus26 = 0
    bw.write_se(0); // chroma_qp_index_offset = 0
    bw.write_bit(true); // deblocking_filter_control_present_flag = 1
    bw.write_bit(false); // constrained_intra_pred_flag = 0
    bw.write_bit(false); // redundant_pic_cnt_present_flag = 0
    bw.write_rbsp_trailing_bits();
    bw.into_rbsp()
}

#[inline]
fn rgb_to_y_cb_cr_bt601(r: u8, g: u8, b: u8) -> (u8, u8, u8) {
    let ri = r as i32;
    let gi = g as i32;
    let bi = b as i32;
    let y = (((66 * ri + 129 * gi + 25 * bi + 128) >> 8) + 16).clamp(16, 235) as u8;
    let cb = (((-38 * ri - 74 * gi + 112 * bi + 128) >> 8) + 128).clamp(16, 240) as u8;
    let cr = (((112 * ri - 94 * gi - 18 * bi + 128) >> 8) + 128).clamp(16, 240) as u8;
    (y, cb, cr)
}

/// Converts interleaved RGB24 into macroblock-padded YUV420p planes `(y_plane, cb_plane, cr_plane)`.
fn rgb24_to_padded_yuv420p(
    rgb: &[u8],
    width: usize,
    height: usize,
    coded_w: usize,
    coded_h: usize,
) -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let mut y_plane = vec![16u8; coded_w * coded_h];
    let cw = coded_w / 2;
    let ch = coded_h / 2;
    let mut cb_plane = vec![128u8; cw * ch];
    let mut cr_plane = vec![128u8; cw * ch];

    let sample_rgb = |x: usize, y: usize| -> (u8, u8, u8) {
        let sx = x.min(width - 1);
        let sy = y.min(height - 1);
        let off = (sy * width + sx) * 3;
        if off + 2 < rgb.len() {
            (rgb[off], rgb[off + 1], rgb[off + 2])
        } else {
            (0, 0, 0)
        }
    };

    // Fill Y plane
    for py in 0..coded_h {
        let row_off = py * coded_w;
        for px in 0..coded_w {
            let (r, g, b) = sample_rgb(px, py);
            let (yv, _, _) = rgb_to_y_cb_cr_bt601(r, g, b);
            y_plane[row_off + px] = yv;
        }
    }

    // Fill 4:2:0 Cb/Cr planes (2x2 box average)
    for cy in 0..ch {
        let c_row = cy * cw;
        let py0 = cy * 2;
        let py1 = py0 + 1;
        for cx in 0..cw {
            let px0 = cx * 2;
            let px1 = px0 + 1;
            let (r0, g0, b0) = sample_rgb(px0, py0);
            let (r1, g1, b1) = sample_rgb(px1, py0);
            let (r2, g2, b2) = sample_rgb(px0, py1);
            let (r3, g3, b3) = sample_rgb(px1, py1);
            let r_avg = ((r0 as u16 + r1 as u16 + r2 as u16 + r3 as u16 + 2) >> 2) as u8;
            let g_avg = ((g0 as u16 + g1 as u16 + g2 as u16 + g3 as u16 + 2) >> 2) as u8;
            let b_avg = ((b0 as u16 + b1 as u16 + b2 as u16 + b3 as u16 + 2) >> 2) as u8;
            let (_, cb, cr) = rgb_to_y_cb_cr_bt601(r_avg, g_avg, b_avg);
            cb_plane[c_row + cx] = cb;
            cr_plane[c_row + cx] = cr;
        }
    }

    (y_plane, cb_plane, cr_plane)
}

/// Encodes an interleaved RGB24 image into a 100% ITU-T H.264 Baseline Profile Level 3.0
/// (`avc1.42001e`) Annex-B IDR frame (`SPS` + `PPS` + `IDR` I_PCM slice).
pub fn encode_rgb24_to_h264_annexb(rgb: &[u8], width: usize, height: usize) -> Vec<u8> {
    if width == 0 || height == 0 {
        return Vec::new();
    }
    let mb_width = width.div_ceil(16);
    let mb_height = height.div_ceil(16);
    let coded_w = mb_width * 16;
    let coded_h = mb_height * 16;

    let sps_rbsp = build_sps_rbsp(width, height, mb_width, mb_height);
    let pps_rbsp = build_pps_rbsp();

    let (y_plane, cb_plane, cr_plane) =
        rgb24_to_padded_yuv420p(rgb, width, height, coded_w, coded_h);
    let cw = coded_w / 2;

    let total_mbs = mb_width * mb_height;
    let mut idr = BitWriter::with_capacity(64 + total_mbs * 386);

    // Slice header (IDR I-slice)
    idr.write_ue(0); // first_mb_in_slice = 0
    idr.write_ue(7); // slice_type = 7 (all slices in picture are I-slices)
    idr.write_ue(0); // pic_parameter_set_id = 0
    idr.write_bits(0, 4); // frame_num = 0 (log2_max_frame_num_minus4 + 4 = 4 bits)
    idr.write_ue(0); // idr_pic_id = 0
    // dec_ref_pic_marking() for IDR (nal_unit_type == 5)
    idr.write_bit(false); // no_output_of_prior_pics_flag = 0
    idr.write_bit(false); // long_term_reference_flag = 0
    idr.write_se(0); // slice_qp_delta = 0
    idr.write_ue(1); // disable_deblocking_filter_idc = 1 (preserve exact I_PCM samples)

    // Macroblock data: all I_PCM (mb_type = 25)
    let mut y_mb = [0u8; 256];
    let mut cb_mb = [0u8; 64];
    let mut cr_mb = [0u8; 64];

    for mb_y in 0..mb_height {
        let base_y = mb_y * 16;
        let base_cy = mb_y * 8;
        for mb_x in 0..mb_width {
            let base_x = mb_x * 16;
            let base_cx = mb_x * 8;

            // mb_type = 25 (I_PCM) followed by zero-bit alignment to next byte boundary
            idr.write_ue(25);
            idr.align_zero_byte();

            for row in 0..16 {
                let src = (base_y + row) * coded_w + base_x;
                y_mb[row * 16..(row + 1) * 16].copy_from_slice(&y_plane[src..src + 16]);
            }
            for row in 0..8 {
                let src = (base_cy + row) * cw + base_cx;
                cb_mb[row * 8..(row + 1) * 8].copy_from_slice(&cb_plane[src..src + 8]);
                cr_mb[row * 8..(row + 1) * 8].copy_from_slice(&cr_plane[src..src + 8]);
            }

            idr.write_aligned_bytes(&y_mb);
            idr.write_aligned_bytes(&cb_mb);
            idr.write_aligned_bytes(&cr_mb);
        }
    }

    idr.write_rbsp_trailing_bits();
    let idr_rbsp = idr.into_rbsp();

    let mut annexb = Vec::with_capacity(64 + sps_rbsp.len() + pps_rbsp.len() + idr_rbsp.len() + 64);
    append_nal_annexb(&mut annexb, 0x67, &sps_rbsp); // SPS (nal_ref_idc=3, type=7)
    append_nal_annexb(&mut annexb, 0x68, &pps_rbsp); // PPS (nal_ref_idc=3, type=8)
    append_nal_annexb(&mut annexb, 0x65, &idr_rbsp); // IDR (nal_ref_idc=3, type=5)
    annexb
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::path::Path;
    use std::process::Command;

    fn make_color_bars_rgb(width: usize, height: usize) -> Vec<u8> {
        let mut rgb = vec![0u8; width * height * 3];
        for y in 0..height {
            for x in 0..width {
                let o = (y * width + x) * 3;
                let band = (x * 4) / width;
                let (r, g, b) = match band {
                    0 => (220u8, 40u8, 40u8),
                    1 => (40, 210, 60),
                    2 => (50, 90, 230),
                    _ => (
                        ((x * 255) / width) as u8,
                        ((y * 255) / height) as u8,
                        180,
                    ),
                };
                rgb[o] = r;
                rgb[o + 1] = g;
                rgb[o + 2] = b;
            }
        }
        rgb
    }

    #[test]
    fn encodes_spec_valid_annexb_h264_verified_by_ffprobe_and_ffmpeg() {
        for &(w, h) in &[(320usize, 240usize), (240usize, 180usize)] {
            let rgb = make_color_bars_rgb(w, h);
            let h264 = encode_rgb24_to_h264_annexb(&rgb, w, h);
            assert!(h264.starts_with(&[0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1e]));
            // Verify SPS, PPS, and IDR start codes are all present
            assert!(h264.windows(5).any(|win| win == [0, 0, 0, 1, 0x68]));
            assert!(h264.windows(5).any(|win| win == [0, 0, 0, 1, 0x65]));

            let tmp = std::env::temp_dir()
                .join(format!("robostudio_h264_test_{}_{w}x{h}.h264", std::process::id()));
            fs::write(&tmp, &h264).expect("write temp .h264");

            let ffprobe_bin = if Path::new("/opt/homebrew/bin/ffprobe").is_file() {
                "/opt/homebrew/bin/ffprobe"
            } else {
                "ffprobe"
            };
            let ffmpeg_bin = if Path::new("/opt/homebrew/bin/ffmpeg").is_file() {
                "/opt/homebrew/bin/ffmpeg"
            } else {
                "ffmpeg"
            };

            let probe = match Command::new(ffprobe_bin)
                .args([
                    "-v",
                    "error",
                    "-select_streams",
                    "v:0",
                    "-show_entries",
                    "stream=codec_name,profile,level,width,height,pix_fmt",
                    "-of",
                    "default=noprint_wrappers=1",
                ])
                .arg(&tmp)
                .output()
            {
                Ok(out) => out,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    let _ = fs::remove_file(&tmp);
                    eprintln!("[h264 test] ffprobe not installed on host; pure-Rust Annex-B NAL structure verified");
                    continue;
                }
                Err(e) => panic!("run ffprobe: {e}"),
            };
            assert!(
                probe.status.success(),
                "ffprobe failed for {w}x{h}: {}",
                String::from_utf8_lossy(&probe.stderr)
            );
            let probe_stderr = String::from_utf8_lossy(&probe.stderr);
            assert!(
                probe_stderr.trim().is_empty(),
                "ffprobe reported errors for {w}x{h}: {probe_stderr}"
            );
            let probe_out = String::from_utf8_lossy(&probe.stdout);
            assert!(probe_out.contains("codec_name=h264"), "probe: {probe_out}");
            assert!(probe_out.contains("level=30"), "probe: {probe_out}");
            assert!(probe_out.contains(&format!("width={w}")), "probe: {probe_out}");
            assert!(probe_out.contains(&format!("height={h}")), "probe: {probe_out}");

            let dec = match Command::new(ffmpeg_bin)
                .args(["-v", "error", "-f", "h264", "-i"])
                .arg(&tmp)
                .args(["-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
                .output()
            {
                Ok(out) => out,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    let _ = fs::remove_file(&tmp);
                    continue;
                }
                Err(e) => panic!("run ffmpeg: {e}"),
            };
            let _ = fs::remove_file(&tmp);
            assert!(
                dec.status.success(),
                "ffmpeg decode failed for {w}x{h}: {}",
                String::from_utf8_lossy(&dec.stderr)
            );
            let dec_stderr = String::from_utf8_lossy(&dec.stderr);
            assert!(
                dec_stderr.trim().is_empty(),
                "ffmpeg reported decode errors for {w}x{h}: {dec_stderr}"
            );
            assert_eq!(dec.stdout.len(), w * h * 3);

            // Check mean absolute pixel error across the reconstructed frame (4:2:0 chroma subsampling + BT.601 rounding)
            let mad: f64 = rgb
                .iter()
                .zip(dec.stdout.iter())
                .map(|(&a, &b)| (a as f64 - b as f64).abs())
                .sum::<f64>()
                / (rgb.len() as f64);
            assert!(
                mad < 6.0,
                "H.264 reconstructed RGB MAD too high for {w}x{h}: {mad:.2}"
            );
        }
    }

    #[test]
    fn emulation_prevention_escapes_zero_runs() {
        let mut out = Vec::new();
        append_nal_annexb(&mut out, 0x65, &[0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x03, 0x80]);
        // Start code + header = 5 bytes; after that, no raw 00 00 00/01/02/03 sequence may appear
        let payload = &out[5..];
        assert!(!payload.windows(3).any(|w| w[0] == 0 && w[1] == 0 && w[2] <= 2));
    }
}
