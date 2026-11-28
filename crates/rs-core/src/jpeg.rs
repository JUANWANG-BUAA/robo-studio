//! Pure-Rust Baseline Sequential DCT JPEG (SOF0, YCbCr 4:2:0) encoder.
//!
//! Zero C dependencies, Annex-K standard luminance & chrominance quantization
//! and Huffman tables, JFIF 1.01 APP0 header, valid `SOI (0xFFD8)..EOI (0xFFD9)`
//! decodable by browsers (`createImageBitmap`) and PIL/libjpeg.

use std::f32::consts::PI;

/// Standard ITU-T T.81 Annex-K Luminance quantization table (natural 8x8 order).
const STD_LUM_QUANT: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61,
    12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77,
    24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103, 99,
];

/// Standard ITU-T T.81 Annex-K Chrominance quantization table (natural 8x8 order).
const STD_CHROM_QUANT: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
];

/// Zigzag scan order mapping zigzag index `0..64` -> natural `row*8 + col`.
const ZIGZAG: [usize; 64] = [
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63,
];

// Standard ITU-T T.81 Annex-K Huffman tables
const DC_LUM_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUM_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const DC_CHROM_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHROM_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const AC_LUM_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUM_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
    0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
    0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16,
    0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
    0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
    0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4,
    0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
    0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

const AC_CHROM_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROM_VALS: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21,
    0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
    0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34,
    0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
    0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
    0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96,
    0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
    0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2,
    0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
    0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

struct HuffTable {
    codes: [u16; 256],
    lens: [u8; 256],
}

impl HuffTable {
    fn from_spec(bits: &[u8; 16], vals: &[u8]) -> Self {
        let mut codes = [0u16; 256];
        let mut lens = [0u8; 256];
        let mut code: u32 = 0;
        let mut vi = 0usize;
        for (bit_len_m1, &count) in bits.iter().enumerate() {
            let bit_len = (bit_len_m1 + 1) as u8;
            for _ in 0..count {
                if vi < vals.len() {
                    let sym = vals[vi] as usize;
                    codes[sym] = code as u16;
                    lens[sym] = bit_len;
                    vi += 1;
                }
                code += 1;
            }
            code <<= 1;
        }
        Self { codes, lens }
    }
}

struct BitWriter<'a> {
    out: &'a mut Vec<u8>,
    bit_buf: u32,
    bit_count: u8,
}

impl<'a> BitWriter<'a> {
    fn new(out: &'a mut Vec<u8>) -> Self {
        Self {
            out,
            bit_buf: 0,
            bit_count: 0,
        }
    }

    #[inline]
    fn write_bits(&mut self, bits: u16, len: u8) {
        if len == 0 {
            return;
        }
        self.bit_buf = (self.bit_buf << len) | ((bits as u32) & ((1u32 << len) - 1));
        self.bit_count += len;
        while self.bit_count >= 8 {
            self.bit_count -= 8;
            let byte = ((self.bit_buf >> self.bit_count) & 0xFF) as u8;
            self.out.push(byte);
            if byte == 0xFF {
                self.out.push(0x00); // JPEG byte stuffing
            }
        }
    }

    fn flush(&mut self) {
        if self.bit_count > 0 {
            let pad = 8 - self.bit_count;
            let byte = (((self.bit_buf << pad) | ((1u32 << pad) - 1)) & 0xFF) as u8;
            self.out.push(byte);
            if byte == 0xFF {
                self.out.push(0x00);
            }
            self.bit_buf = 0;
            self.bit_count = 0;
        }
    }
}

fn build_quant_table(base: &[u8; 64], quality: u8) -> [u8; 64] {
    let q = quality.clamp(1, 100) as i32;
    let scale = if q < 50 { 5000 / q } else { 200 - q * 2 };
    let mut out = [0u8; 64];
    for i in 0..64 {
        let v = ((base[i] as i32) * scale + 50) / 100;
        out[i] = v.clamp(1, 255) as u8;
    }
    out
}

/// Precomputed orthonormal 8x8 DCT-II basis `C[u][x] = alpha(u) * cos((2x+1)u*pi/16)`.
fn build_dct_matrix() -> [[f32; 8]; 8] {
    let mut m = [[0.0f32; 8]; 8];
    for (u, row) in m.iter_mut().enumerate() {
        let alpha = if u == 0 {
            (1.0f32 / 8.0).sqrt()
        } else {
            (2.0f32 / 8.0).sqrt()
        };
        for (x, cell) in row.iter_mut().enumerate() {
            *cell = alpha * (((2 * x + 1) as f32) * (u as f32) * PI / 16.0).cos();
        }
    }
    m
}

/// Separable 2D Forward DCT: `out = C * block * C^T`.
#[inline]
fn fdct_8x8(block: &[f32; 64], c: &[[f32; 8]; 8]) -> [f32; 64] {
    let mut tmp = [0.0f32; 64];
    // Row transform: tmp[r][v] = sum_k block[r][k] * C[v][k]
    for r in 0..8 {
        let row_off = r * 8;
        for v in 0..8 {
            let cv = &c[v];
            let mut sum = 0.0f32;
            for k in 0..8 {
                sum += block[row_off + k] * cv[k];
            }
            tmp[row_off + v] = sum;
        }
    }
    // Column transform: out[u][v] = sum_r C[u][r] * tmp[r][v]
    let mut out = [0.0f32; 64];
    for u in 0..8 {
        let cu = &c[u];
        for v in 0..8 {
            let mut sum = 0.0f32;
            for r in 0..8 {
                sum += cu[r] * tmp[r * 8 + v];
            }
            out[u * 8 + v] = sum;
        }
    }
    out
}

#[inline]
fn category_and_bits(val: i32) -> (u8, u16) {
    if val == 0 {
        return (0, 0);
    }
    let abs_v = val.unsigned_abs();
    let cat = (32 - abs_v.leading_zeros()) as u8;
    let bits = if val > 0 {
        val as u16
    } else {
        ((val + ((1i32 << cat) - 1)) as u16) & ((1u16 << cat) - 1)
    };
    (cat, bits)
}

#[allow(clippy::too_many_arguments)]
fn encode_block(
    block: &[f32; 64],
    dct_mat: &[[f32; 8]; 8],
    inv_quant: &[f32; 64],
    dc_table: &HuffTable,
    ac_table: &HuffTable,
    prev_dc: &mut i32,
    bw: &mut BitWriter<'_>,
) {
    let coeffs = fdct_8x8(block, dct_mat);
    let mut zz = [0i32; 64];
    for i in 0..64 {
        let nat = ZIGZAG[i];
        zz[i] = (coeffs[nat] * inv_quant[nat]).round() as i32;
    }

    // DC differential coding
    let diff = zz[0] - *prev_dc;
    *prev_dc = zz[0];
    let (dc_cat, dc_bits) = category_and_bits(diff);
    let dc_sym = dc_cat as usize;
    bw.write_bits(dc_table.codes[dc_sym], dc_table.lens[dc_sym]);
    if dc_cat > 0 {
        bw.write_bits(dc_bits, dc_cat);
    }

    // AC run-length coding
    let mut last_nz = 63usize;
    while last_nz > 0 && zz[last_nz] == 0 {
        last_nz -= 1;
    }
    if last_nz == 0 {
        // EOB
        bw.write_bits(ac_table.codes[0x00], ac_table.lens[0x00]);
        return;
    }

    let mut run = 0u8;
    for &ac in &zz[1..=last_nz] {
        if ac == 0 {
            run += 1;
            if run == 16 {
                bw.write_bits(ac_table.codes[0xF0], ac_table.lens[0xF0]);
                run = 0;
            }
        } else {
            let (cat, bits) = category_and_bits(ac);
            let sym = ((run << 4) | cat) as usize;
            bw.write_bits(ac_table.codes[sym], ac_table.lens[sym]);
            bw.write_bits(bits, cat);
            run = 0;
        }
    }
    if last_nz < 63 {
        bw.write_bits(ac_table.codes[0x00], ac_table.lens[0x00]);
    }
}

fn write_dqt(out: &mut Vec<u8>, id: u8, table_natural: &[u8; 64]) {
    out.extend_from_slice(&[0xFF, 0xDB, 0x00, 67, id]);
    for &nat in &ZIGZAG {
        out.push(table_natural[nat]);
    }
}

fn write_dht(out: &mut Vec<u8>, class_id: u8, bits: &[u8; 16], vals: &[u8]) {
    let len = (2 + 1 + 16 + vals.len()) as u16;
    out.push(0xFF);
    out.push(0xC4);
    out.extend_from_slice(&len.to_be_bytes());
    out.push(class_id);
    out.extend_from_slice(bits);
    out.extend_from_slice(vals);
}

/// Encodes an RGB24 pixel buffer (`width * height * 3` bytes) into a standard Baseline JPEG (SOF0, 4:2:0).
///
/// `quality` is clamped to `1..=100` (recommended `65..=85`).
pub fn encode_rgb24_to_jpeg(width: u32, height: u32, rgb24: &[u8], quality: u8) -> Vec<u8> {
    let w = width as usize;
    let h = height as usize;
    if w == 0 || h == 0 || rgb24.len() < w.saturating_mul(h).saturating_mul(3) {
        return Vec::new();
    }

    let q_lum = build_quant_table(&STD_LUM_QUANT, quality);
    let q_chrom = build_quant_table(&STD_CHROM_QUANT, quality);
    let mut inv_q_lum = [0.0f32; 64];
    let mut inv_q_chrom = [0.0f32; 64];
    for i in 0..64 {
        inv_q_lum[i] = 1.0 / (q_lum[i] as f32);
        inv_q_chrom[i] = 1.0 / (q_chrom[i] as f32);
    }

    let dct_mat = build_dct_matrix();
    let dc_lum = HuffTable::from_spec(&DC_LUM_BITS, &DC_LUM_VALS);
    let ac_lum = HuffTable::from_spec(&AC_LUM_BITS, &AC_LUM_VALS);
    let dc_chrom = HuffTable::from_spec(&DC_CHROM_BITS, &DC_CHROM_VALS);
    let ac_chrom = HuffTable::from_spec(&AC_CHROM_BITS, &AC_CHROM_VALS);

    // Pre-convert full image to Y, Cb, Cr planes (level-shifted by -128.0)
    let mut y_plane = vec![0.0f32; w * h];
    let mut cb_plane = vec![0.0f32; w * h];
    let mut cr_plane = vec![0.0f32; w * h];
    for idx in 0..(w * h) {
        let o = idx * 3;
        let r = rgb24[o] as f32;
        let g = rgb24[o + 1] as f32;
        let b = rgb24[o + 2] as f32;
        y_plane[idx] = 0.299 * r + 0.587 * g + 0.114 * b - 128.0;
        cb_plane[idx] = -0.168736 * r - 0.331264 * g + 0.5 * b;
        cr_plane[idx] = 0.5 * r - 0.418688 * g - 0.081312 * b;
    }

    let mut out = Vec::with_capacity((w * h / 4).max(1024));

    // SOI
    out.extend_from_slice(&[0xFF, 0xD8]);
    // APP0 (JFIF 1.01)
    out.extend_from_slice(&[
        0xFF, 0xE0, 0x00, 0x10, b'J', b'F', b'I', b'F', 0x00, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00,
        0x01, 0x00, 0x00,
    ]);
    // DQT (Luminance = 0, Chrominance = 1)
    write_dqt(&mut out, 0, &q_lum);
    write_dqt(&mut out, 1, &q_chrom);

    // SOF0 (Baseline DCT, 4:2:0)
    out.extend_from_slice(&[0xFF, 0xC0, 0x00, 17, 8]);
    out.extend_from_slice(&(height as u16).to_be_bytes());
    out.extend_from_slice(&(width as u16).to_be_bytes());
    out.extend_from_slice(&[
        3, // 3 components
        1, 0x22, 0, // Y: 2x2 sampling, quant table 0
        2, 0x11, 1, // Cb: 1x1 sampling, quant table 1
        3, 0x11, 1, // Cr: 1x1 sampling, quant table 1
    ]);

    // DHT (DC/AC Lum + Chrom)
    write_dht(&mut out, 0x00, &DC_LUM_BITS, &DC_LUM_VALS);
    write_dht(&mut out, 0x10, &AC_LUM_BITS, &AC_LUM_VALS);
    write_dht(&mut out, 0x01, &DC_CHROM_BITS, &DC_CHROM_VALS);
    write_dht(&mut out, 0x11, &AC_CHROM_BITS, &AC_CHROM_VALS);

    // SOS
    out.extend_from_slice(&[
        0xFF, 0xDA, 0x00, 12, 3,
        1, 0x00, // Y -> DC 0, AC 0
        2, 0x11, // Cb -> DC 1, AC 1
        3, 0x11, // Cr -> DC 1, AC 1
        0x00, 0x3F, 0x00,
    ]);

    let mut bw = BitWriter::new(&mut out);
    let mut prev_dc_y = 0i32;
    let mut prev_dc_cb = 0i32;
    let mut prev_dc_cr = 0i32;

    let mcu_rows = (h + 15) / 16;
    let mcu_cols = (w + 15) / 16;

    let mut y_blk = [0.0f32; 64];
    let mut cb_blk = [0.0f32; 64];
    let mut cr_blk = [0.0f32; 64];

    for mr in 0..mcu_rows {
        let base_y = mr * 16;
        for mc in 0..mcu_cols {
            let base_x = mc * 16;

            // 4 Luminance 8x8 blocks (TL, TR, BL, BR)
            for by in 0..2 {
                for bx in 0..2 {
                    let oy = base_y + by * 8;
                    let ox = base_x + bx * 8;
                    for r in 0..8 {
                        let py = (oy + r).min(h - 1);
                        let row_off = py * w;
                        for c in 0..8 {
                            let px = (ox + c).min(w - 1);
                            y_blk[r * 8 + c] = y_plane[row_off + px];
                        }
                    }
                    encode_block(
                        &y_blk,
                        &dct_mat,
                        &inv_q_lum,
                        &dc_lum,
                        &ac_lum,
                        &mut prev_dc_y,
                        &mut bw,
                    );
                }
            }

            // 2x2 box-filtered Cb & Cr 8x8 blocks
            for r in 0..8 {
                let y0 = (base_y + r * 2).min(h - 1);
                let y1 = (base_y + r * 2 + 1).min(h - 1);
                for c in 0..8 {
                    let x0 = (base_x + c * 2).min(w - 1);
                    let x1 = (base_x + c * 2 + 1).min(w - 1);
                    let i00 = y0 * w + x0;
                    let i01 = y0 * w + x1;
                    let i10 = y1 * w + x0;
                    let i11 = y1 * w + x1;
                    cb_blk[r * 8 + c] =
                        0.25 * (cb_plane[i00] + cb_plane[i01] + cb_plane[i10] + cb_plane[i11]);
                    cr_blk[r * 8 + c] =
                        0.25 * (cr_plane[i00] + cr_plane[i01] + cr_plane[i10] + cr_plane[i11]);
                }
            }

            encode_block(
                &cb_blk,
                &dct_mat,
                &inv_q_chrom,
                &dc_chrom,
                &ac_chrom,
                &mut prev_dc_cb,
                &mut bw,
            );
            encode_block(
                &cr_blk,
                &dct_mat,
                &inv_q_chrom,
                &dc_chrom,
                &ac_chrom,
                &mut prev_dc_cr,
                &mut bw,
            );
        }
    }

    bw.flush();
    // EOI
    out.extend_from_slice(&[0xFF, 0xD9]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_valid_baseline_jpeg_with_high_compression_ratio() {
        let w = 320u32;
        let h = 240u32;
        let mut rgb = vec![0u8; (w * h * 3) as usize];
        for y in 0..h {
            for x in 0..w {
                let o = ((y * w + x) * 3) as usize;
                // Smooth gradient + architectural blocks
                let r = if x > 80 && x < 240 && y > 60 && y < 180 {
                    190
                } else {
                    ((x * 255) / w) as u8
                };
                let g = ((y * 255) / h) as u8;
                let b = (((x + y) * 128) / (w + h)) as u8;
                rgb[o] = r;
                rgb[o + 1] = g;
                rgb[o + 2] = b;
            }
        }

        let jpeg = encode_rgb24_to_jpeg(w, h, &rgb, 75);
        assert!(jpeg.len() > 128);
        assert_eq!(&jpeg[..2], &[0xFF, 0xD8], "missing JPEG SOI");
        assert_eq!(&jpeg[jpeg.len() - 2..], &[0xFF, 0xD9], "missing JPEG EOI");

        let ratio = rgb.len() as f64 / jpeg.len() as f64;
        assert!(
            ratio > 10.0,
            "expected >10x compression ratio on 320x240 image, got {ratio:.2}x (raw={}, jpeg={})",
            rgb.len(),
            jpeg.len()
        );

        // Also test non-16-aligned dimensions (240x180 -> 180 % 16 == 4)
        let w2 = 240u32;
        let h2 = 180u32;
        let rgb2 = vec![96u8; (w2 * h2 * 3) as usize];
        let jpeg2 = encode_rgb24_to_jpeg(w2, h2, &rgb2, 70);
        assert_eq!(&jpeg2[..2], &[0xFF, 0xD8]);
        assert_eq!(&jpeg2[jpeg2.len() - 2..], &[0xFF, 0xD9]);
        assert!(rgb2.len() as f64 / jpeg2.len() as f64 > 20.0);
    }
}
