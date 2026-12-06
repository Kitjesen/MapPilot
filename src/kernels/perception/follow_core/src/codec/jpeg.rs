//! Baseline ITU-T T.81 JPEG encoding for BGR images.

use base64::engine::general_purpose::STANDARD as BASE64;
use base64::Engine;
use std::sync::OnceLock;

#[rustfmt::skip]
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

#[rustfmt::skip]
const STD_LUM_QUANT: [u16; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61,
    12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68, 109, 103, 77,
    24, 35, 55, 64, 81, 104, 113, 92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103, 99,
];

#[rustfmt::skip]
const STD_CHR_QUANT: [u16; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
];

const DC_LUM_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_LUM_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const DC_CHR_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_CHR_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];

const AC_LUM_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
#[rustfmt::skip]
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

const AC_CHR_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
#[rustfmt::skip]
const AC_CHR_VALS: [u8; 162] = [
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
    codes: [(u16, u8); 256],
}

impl HuffTable {
    fn from_spec(bits: &[u8; 16], vals: &[u8]) -> Self {
        let mut codes = [(0u16, 0u8); 256];
        let mut code = 0u32;
        let mut idx = 0usize;
        for (len_minus_1, &count) in bits.iter().enumerate() {
            let bit_len = (len_minus_1 + 1) as u8;
            for _ in 0..count {
                if idx < vals.len() {
                    codes[vals[idx] as usize] = (code as u16, bit_len);
                    idx += 1;
                }
                code += 1;
            }
            code <<= 1;
        }
        Self { codes }
    }
}

struct JpegTables {
    dc_lum: HuffTable,
    dc_chr: HuffTable,
    ac_lum: HuffTable,
    ac_chr: HuffTable,
}

static JPEG_TABLES: OnceLock<JpegTables> = OnceLock::new();

fn jpeg_tables() -> &'static JpegTables {
    JPEG_TABLES.get_or_init(|| JpegTables {
        dc_lum: HuffTable::from_spec(&DC_LUM_BITS, &DC_LUM_VALS),
        dc_chr: HuffTable::from_spec(&DC_CHR_BITS, &DC_CHR_VALS),
        ac_lum: HuffTable::from_spec(&AC_LUM_BITS, &AC_LUM_VALS),
        ac_chr: HuffTable::from_spec(&AC_CHR_BITS, &AC_CHR_VALS),
    })
}

struct BitWriter {
    out: Vec<u8>,
    acc: u64,
    bits: u8,
}

impl BitWriter {
    fn with_capacity(cap: usize) -> Self {
        Self {
            out: Vec::with_capacity(cap),
            acc: 0,
            bits: 0,
        }
    }

    #[inline(always)]
    fn write_bits(&mut self, value: u16, len: u8) {
        if len == 0 {
            return;
        }
        let mask = (1u64 << len) - 1;
        self.acc = (self.acc << len) | ((value as u64) & mask);
        self.bits += len;
        if self.bits >= 32 {
            self.flush_u32();
        }
    }

    #[inline]
    fn flush_u32(&mut self) {
        self.bits -= 32;
        let w = (self.acc >> self.bits) as u32;
        // SWAR check for any 0xFF byte inside the 32-bit word (`has_zero(!w)`).
        let nw = !w;
        let has_ff = nw.wrapping_sub(0x0101_0101) & !nw & 0x8080_8080;
        let bytes = w.to_be_bytes();
        if has_ff == 0 {
            self.out.extend_from_slice(&bytes);
        } else {
            for b in bytes {
                self.out.push(b);
                if b == 0xFF {
                    self.out.push(0x00);
                }
            }
        }
    }

    fn flush_stuffed(&mut self) {
        while self.bits >= 8 {
            self.bits -= 8;
            let byte = ((self.acc >> self.bits) & 0xFF) as u8;
            self.out.push(byte);
            if byte == 0xFF {
                self.out.push(0x00);
            }
        }
        if self.bits > 0 {
            let pad = 8 - self.bits;
            self.acc = (self.acc << pad) | ((1u64 << pad) - 1);
            let byte = (self.acc & 0xFF) as u8;
            self.out.push(byte);
            if byte == 0xFF {
                self.out.push(0x00);
            }
            self.bits = 0;
        }
    }
}

fn scaled_quant_table(base: &[u16; 64], quality: u8) -> [u8; 64] {
    let q = quality.clamp(1, 100) as i32;
    let scale = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut out = [1u8; 64];
    for i in 0..64 {
        let v = ((base[i] as i32) * scale + 50) / 100;
        out[i] = v.clamp(1, 255) as u8;
    }
    out
}

const FIX_0_298631336: i32 = 2446;
const FIX_0_390180644: i32 = 3196;
const FIX_0_541196100: i32 = 4433;
const FIX_0_765366865: i32 = 6270;
const FIX_0_899976223: i32 = 7373;
const FIX_1_175875602: i32 = 9633;
const FIX_1_501321110: i32 = 12299;
const FIX_1_847759065: i32 = 15137;
const FIX_1_961570560: i32 = 16069;
const FIX_2_053119869: i32 = 16819;
const FIX_2_562915447: i32 = 20995;
const FIX_3_072711026: i32 = 25172;
const PASS1_BITS: u32 = 2;
const CONST_BITS: u32 = 13;

#[inline(always)]
fn descale_i32(x: i32, n: u32) -> i32 {
    (x + (1 << (n - 1))) >> n
}

/// Exact integer IJG Loeffler 8x8 forward DCT (outputs `8 * orthonormal_2d_dct`, zero floats).
#[inline]
pub(crate) fn jfdctint_2d(data: &mut [i32; 64]) {
    // Pass 1: rows (output scaled by `2^PASS1_BITS * sqrt(8)`).
    for row in 0..8 {
        let r = row * 8;
        let tmp0 = data[r] + data[r + 7];
        let tmp7 = data[r] - data[r + 7];
        let tmp1 = data[r + 1] + data[r + 6];
        let tmp6 = data[r + 1] - data[r + 6];
        let tmp2 = data[r + 2] + data[r + 5];
        let tmp5 = data[r + 2] - data[r + 5];
        let tmp3 = data[r + 3] + data[r + 4];
        let tmp4 = data[r + 3] - data[r + 4];

        let tmp10 = tmp0 + tmp3;
        let tmp13 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp12 = tmp1 - tmp2;

        data[r] = (tmp10 + tmp11) << PASS1_BITS;
        data[r + 4] = (tmp10 - tmp11) << PASS1_BITS;
        let z1 = (tmp12 + tmp13) * FIX_0_541196100;
        data[r + 2] = descale_i32(z1 + tmp13 * FIX_0_765366865, CONST_BITS - PASS1_BITS);
        data[r + 6] = descale_i32(z1 - tmp12 * FIX_1_847759065, CONST_BITS - PASS1_BITS);

        let z1o = tmp7 + tmp4;
        let z2o = tmp6 + tmp5;
        let z3o = tmp7 + tmp5;
        let z4o = tmp6 + tmp4;
        let z5 = (z3o + z4o) * FIX_1_175875602;
        let t4 = tmp4 * FIX_0_298631336;
        let t5 = tmp5 * FIX_2_053119869;
        let t6 = tmp6 * FIX_3_072711026;
        let t7 = tmp7 * FIX_1_501321110;
        let z1s = z1o * (-FIX_0_899976223);
        let z2s = z2o * (-FIX_2_562915447);
        let z3 = z3o * (-FIX_0_390180644) + z5;
        let z4 = z4o * (-FIX_1_961570560) + z5;

        data[r + 7] = descale_i32(t4 + z1s + z4, CONST_BITS - PASS1_BITS);
        data[r + 5] = descale_i32(t5 + z2s + z3, CONST_BITS - PASS1_BITS);
        data[r + 3] = descale_i32(t6 + z2s + z4, CONST_BITS - PASS1_BITS);
        data[r + 1] = descale_i32(t7 + z1s + z3, CONST_BITS - PASS1_BITS);
    }

    // Pass 2: columns (descales to `8 * orthonormal_2d_dct`).
    for col in 0..8 {
        let tmp0 = data[col] + data[56 + col];
        let tmp7 = data[col] - data[56 + col];
        let tmp1 = data[8 + col] + data[48 + col];
        let tmp6 = data[8 + col] - data[48 + col];
        let tmp2 = data[16 + col] + data[40 + col];
        let tmp5 = data[16 + col] - data[40 + col];
        let tmp3 = data[24 + col] + data[32 + col];
        let tmp4 = data[24 + col] - data[32 + col];

        let tmp10 = tmp0 + tmp3;
        let tmp13 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp12 = tmp1 - tmp2;

        data[col] = descale_i32(tmp10 + tmp11, PASS1_BITS);
        data[32 + col] = descale_i32(tmp10 - tmp11, PASS1_BITS);
        let z1 = (tmp12 + tmp13) * FIX_0_541196100;
        data[16 + col] = descale_i32(z1 + tmp13 * FIX_0_765366865, CONST_BITS + PASS1_BITS);
        data[48 + col] = descale_i32(z1 - tmp12 * FIX_1_847759065, CONST_BITS + PASS1_BITS);

        let z1o = tmp7 + tmp4;
        let z2o = tmp6 + tmp5;
        let z3o = tmp7 + tmp5;
        let z4o = tmp6 + tmp4;
        let z5 = (z3o + z4o) * FIX_1_175875602;
        let t4 = tmp4 * FIX_0_298631336;
        let t5 = tmp5 * FIX_2_053119869;
        let t6 = tmp6 * FIX_3_072711026;
        let t7 = tmp7 * FIX_1_501321110;
        let z1s = z1o * (-FIX_0_899976223);
        let z2s = z2o * (-FIX_2_562915447);
        let z3 = z3o * (-FIX_0_390180644) + z5;
        let z4 = z4o * (-FIX_1_961570560) + z5;

        data[56 + col] = descale_i32(t4 + z1s + z4, CONST_BITS + PASS1_BITS);
        data[40 + col] = descale_i32(t5 + z2s + z3, CONST_BITS + PASS1_BITS);
        data[24 + col] = descale_i32(t6 + z2s + z4, CONST_BITS + PASS1_BITS);
        data[8 + col] = descale_i32(t7 + z1s + z3, CONST_BITS + PASS1_BITS);
    }
}

fn build_quant_recip(quant_nat: &[u8; 64]) -> [(u32, u64); 64] {
    let mut out = [(0u32, 0u64); 64];
    for i in 0..64 {
        let div = 8u64 * (quant_nat[i] as u64);
        let recip = (1u64 << 32).div_ceil(div);
        out[i] = ((div >> 1) as u32, recip);
    }
    out
}

#[inline(always)]
fn quantize_coeff(coeff: i32, half: u32, recip: u64) -> i32 {
    let q = ((coeff.unsigned_abs() + half) as u64 * recip) >> 32;
    if coeff >= 0 {
        q as i32
    } else {
        -(q as i32)
    }
}

#[inline]
fn encode_block(
    block: &mut [i32; 64],
    q_recip: &[(u32, u64); 64],
    prev_dc: &mut i32,
    dc_huff: &HuffTable,
    ac_huff: &HuffTable,
    bw: &mut BitWriter,
) {
    jfdctint_2d(block);

    let dc = quantize_coeff(block[0], q_recip[0].0, q_recip[0].1);
    let diff = dc - *prev_dc;
    *prev_dc = dc;
    let (dc_cat, dc_bits) = encode_vli(diff);
    let (code, len) = dc_huff.codes[dc_cat as usize];
    bw.write_bits(code, len);
    if dc_cat > 0 {
        bw.write_bits(dc_bits, dc_cat);
    }

    let mut last_nz = 0usize;
    let mut zz = [0i32; 64];
    for k in 1..64 {
        let zi = ZIGZAG[k];
        let (half, recip) = q_recip[zi];
        let qv = quantize_coeff(block[zi], half, recip);
        zz[k] = qv;
        if qv != 0 {
            last_nz = k;
        }
    }

    let mut k = 1usize;
    while k <= last_nz {
        let mut zeroes = 0u8;
        while zz[k] == 0 {
            zeroes += 1;
            k += 1;
            if zeroes == 16 {
                let (c, l) = ac_huff.codes[0xF0];
                bw.write_bits(c, l);
                zeroes = 0;
            }
        }
        let (cat, bits) = encode_vli(zz[k]);
        let sym = ((zeroes << 4) | cat) as usize;
        let (c, l) = ac_huff.codes[sym];
        bw.write_bits(c, l);
        bw.write_bits(bits, cat);
        k += 1;
    }
    if last_nz < 63 {
        let (c, l) = ac_huff.codes[0x00];
        bw.write_bits(c, l);
    }
}

#[inline(always)]
fn encode_vli(val: i32) -> (u8, u16) {
    if val == 0 {
        return (0, 0);
    }
    let abs_v = val.unsigned_abs();
    let cat = (32 - abs_v.leading_zeros()) as u8;
    let bits = if val > 0 {
        val as u16
    } else {
        ((val - 1) & ((1i32 << cat) - 1)) as u16
    };
    (cat, bits)
}

fn write_dqt(out: &mut Vec<u8>, id: u8, table_nat: &[u8; 64]) {
    out.extend_from_slice(&[0xFF, 0xDB, 0x00, 67, id]);
    for &idx in &ZIGZAG {
        out.push(table_nat[idx]);
    }
}

fn write_dht(out: &mut Vec<u8>, class_id: u8, bits: &[u8; 16], vals: &[u8]) {
    let len = (2 + 1 + 16 + vals.len()) as u16;
    out.extend_from_slice(&[0xFF, 0xC4, (len >> 8) as u8, len as u8, class_id]);
    out.extend_from_slice(bits);
    out.extend_from_slice(vals);
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn encode_mcu_420(
    bgr: &[u8],
    row_stride: usize,
    w: usize,
    h: usize,
    bx: usize,
    by: usize,
    interior: bool,
    lum_recip: &[(u32, u64); 64],
    chr_recip: &[(u32, u64); 64],
    tables: &JpegTables,
    prev_y: &mut i32,
    prev_cb: &mut i32,
    prev_cr: &mut i32,
    bw: &mut BitWriter,
) {
    let mut y00 = [0i32; 64];
    let mut y01 = [0i32; 64];
    let mut y10 = [0i32; 64];
    let mut y11 = [0i32; 64];
    let mut cb_blk = [0i32; 64];
    let mut cr_blk = [0i32; 64];

    #[inline(always)]
    fn rgb_y(b: i32, g: i32, r: i32) -> i32 {
        ((19595 * r + 38470 * g + 7471 * b + 32768) >> 16) - 128
    }

    #[inline(always)]
    fn rgb_cb_cr(b4: i32, g4: i32, r4: i32) -> (i32, i32) {
        let cb = (-11056 * r4 - 21712 * g4 + 32768 * b4 + 131_072) >> 18;
        let cr = (32768 * r4 - 27440 * g4 - 5328 * b4 + 131_072) >> 18;
        (cb, cr)
    }

    if interior {
        for half_y in 0..2usize {
            let y_base = by + half_y * 8;
            let c_row_off = half_y * 32;
            for cy4 in 0..4usize {
                let r0_off = (y_base + cy4 * 2) * row_stride + bx * 3;
                let r1_off = r0_off + row_stride;
                let row0 = &bgr[r0_off..r0_off + 48];
                let row1 = &bgr[r1_off..r1_off + 48];
                let yr0 = cy4 * 16;
                let yr1 = yr0 + 8;
                let (yl, yr) = if half_y == 0 {
                    (&mut y00, &mut y01)
                } else {
                    (&mut y10, &mut y11)
                };
                for cx4 in 0..4usize {
                    let p0 = cx4 * 6;
                    let p1 = p0 + 3;
                    let (b00, g00, r00) =
                        (row0[p0] as i32, row0[p0 + 1] as i32, row0[p0 + 2] as i32);
                    let (b01, g01, r01) =
                        (row0[p1] as i32, row0[p1 + 1] as i32, row0[p1 + 2] as i32);
                    let (b10, g10, r10) =
                        (row1[p0] as i32, row1[p0 + 1] as i32, row1[p0 + 2] as i32);
                    let (b11, g11, r11) =
                        (row1[p1] as i32, row1[p1 + 1] as i32, row1[p1 + 2] as i32);
                    let yx = cx4 * 2;
                    yl[yr0 + yx] = rgb_y(b00, g00, r00);
                    yl[yr0 + yx + 1] = rgb_y(b01, g01, r01);
                    yl[yr1 + yx] = rgb_y(b10, g10, r10);
                    yl[yr1 + yx + 1] = rgb_y(b11, g11, r11);
                    let (cb, cr) = rgb_cb_cr(
                        b00 + b01 + b10 + b11,
                        g00 + g01 + g10 + g11,
                        r00 + r01 + r10 + r11,
                    );
                    let c_idx = c_row_off + cy4 * 8 + cx4;
                    cb_blk[c_idx] = cb;
                    cr_blk[c_idx] = cr;
                }
                for cx4 in 0..4usize {
                    let p0 = 24 + cx4 * 6;
                    let p1 = p0 + 3;
                    let (b00, g00, r00) =
                        (row0[p0] as i32, row0[p0 + 1] as i32, row0[p0 + 2] as i32);
                    let (b01, g01, r01) =
                        (row0[p1] as i32, row0[p1 + 1] as i32, row0[p1 + 2] as i32);
                    let (b10, g10, r10) =
                        (row1[p0] as i32, row1[p0 + 1] as i32, row1[p0 + 2] as i32);
                    let (b11, g11, r11) =
                        (row1[p1] as i32, row1[p1 + 1] as i32, row1[p1 + 2] as i32);
                    let yx = cx4 * 2;
                    yr[yr0 + yx] = rgb_y(b00, g00, r00);
                    yr[yr0 + yx + 1] = rgb_y(b01, g01, r01);
                    yr[yr1 + yx] = rgb_y(b10, g10, r10);
                    yr[yr1 + yx + 1] = rgb_y(b11, g11, r11);
                    let (cb, cr) = rgb_cb_cr(
                        b00 + b01 + b10 + b11,
                        g00 + g01 + g10 + g11,
                        r00 + r01 + r10 + r11,
                    );
                    let c_idx = c_row_off + cy4 * 8 + 4 + cx4;
                    cb_blk[c_idx] = cb;
                    cr_blk[c_idx] = cr;
                }
            }
        }
    } else {
        let px_rgb = |sy: usize, sx: usize| -> (i32, i32, i32) {
            let off = sy.min(h - 1) * row_stride + sx.min(w - 1) * 3;
            (bgr[off] as i32, bgr[off + 1] as i32, bgr[off + 2] as i32)
        };
        for half_y in 0..2usize {
            let y_base = by + half_y * 8;
            let c_row_off = half_y * 32;
            for cy4 in 0..4usize {
                let py0 = y_base + cy4 * 2;
                let py1 = py0 + 1;
                let yr0 = cy4 * 16;
                let yr1 = yr0 + 8;
                let (yl, yr) = if half_y == 0 {
                    (&mut y00, &mut y01)
                } else {
                    (&mut y10, &mut y11)
                };
                for cx4 in 0..4usize {
                    let px0 = bx + cx4 * 2;
                    let (b00, g00, r00) = px_rgb(py0, px0);
                    let (b01, g01, r01) = px_rgb(py0, px0 + 1);
                    let (b10, g10, r10) = px_rgb(py1, px0);
                    let (b11, g11, r11) = px_rgb(py1, px0 + 1);
                    let yx = cx4 * 2;
                    yl[yr0 + yx] = rgb_y(b00, g00, r00);
                    yl[yr0 + yx + 1] = rgb_y(b01, g01, r01);
                    yl[yr1 + yx] = rgb_y(b10, g10, r10);
                    yl[yr1 + yx + 1] = rgb_y(b11, g11, r11);
                    let (cb, cr) = rgb_cb_cr(
                        b00 + b01 + b10 + b11,
                        g00 + g01 + g10 + g11,
                        r00 + r01 + r10 + r11,
                    );
                    let c_idx = c_row_off + cy4 * 8 + cx4;
                    cb_blk[c_idx] = cb;
                    cr_blk[c_idx] = cr;
                }
                for cx4 in 0..4usize {
                    let px0 = bx + 8 + cx4 * 2;
                    let (b00, g00, r00) = px_rgb(py0, px0);
                    let (b01, g01, r01) = px_rgb(py0, px0 + 1);
                    let (b10, g10, r10) = px_rgb(py1, px0);
                    let (b11, g11, r11) = px_rgb(py1, px0 + 1);
                    let yx = cx4 * 2;
                    yr[yr0 + yx] = rgb_y(b00, g00, r00);
                    yr[yr0 + yx + 1] = rgb_y(b01, g01, r01);
                    yr[yr1 + yx] = rgb_y(b10, g10, r10);
                    yr[yr1 + yx + 1] = rgb_y(b11, g11, r11);
                    let (cb, cr) = rgb_cb_cr(
                        b00 + b01 + b10 + b11,
                        g00 + g01 + g10 + g11,
                        r00 + r01 + r10 + r11,
                    );
                    let c_idx = c_row_off + cy4 * 8 + 4 + cx4;
                    cb_blk[c_idx] = cb;
                    cr_blk[c_idx] = cr;
                }
            }
        }
    }

    encode_block(
        &mut y00,
        lum_recip,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut y01,
        lum_recip,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut y10,
        lum_recip,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut y11,
        lum_recip,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut cb_blk,
        chr_recip,
        prev_cb,
        &tables.dc_chr,
        &tables.ac_chr,
        bw,
    );
    encode_block(
        &mut cr_blk,
        chr_recip,
        prev_cr,
        &tables.dc_chr,
        &tables.ac_chr,
        bw,
    );
}

/// Encode tightly packed `width x height x 3` BGR8 pixels into a baseline 4:2:0 JFIF JPEG.
pub fn encode_bgr_jpeg(
    bgr: &[u8],
    width: u32,
    height: u32,
    quality: u8,
) -> Result<Vec<u8>, String> {
    if width == 0 || height == 0 || width > u16::MAX as u32 || height > u16::MAX as u32 {
        return Err("invalid image dimensions for JPEG encoding".to_owned());
    }
    let w = width as usize;
    let h = height as usize;
    let expected = w
        .checked_mul(h)
        .and_then(|n| n.checked_mul(3))
        .ok_or_else(|| "image size overflow".to_owned())?;
    if bgr.len() < expected {
        return Err("BGR buffer smaller than width * height * 3".to_owned());
    }

    let lum_q = scaled_quant_table(&STD_LUM_QUANT, quality);
    let chr_q = scaled_quant_table(&STD_CHR_QUANT, quality);
    let lum_recip = build_quant_recip(&lum_q);
    let chr_recip = build_quant_recip(&chr_q);
    let tables = jpeg_tables();

    let mut bw = BitWriter::with_capacity((expected / 5).max(1024));
    bw.out.extend_from_slice(&[
        0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, b'J', b'F', b'I', b'F', 0x00, 0x01, 0x01, 0x00, 0x00,
        0x01, 0x00, 0x01, 0x00, 0x00,
    ]);
    write_dqt(&mut bw.out, 0, &lum_q);
    write_dqt(&mut bw.out, 1, &chr_q);

    // SOF0 (8-bit, 4:2:0 YCbCr: Y=0x22, Cb=0x11, Cr=0x11).
    bw.out.extend_from_slice(&[
        0xFF,
        0xC0,
        0x00,
        17,
        8,
        (height >> 8) as u8,
        height as u8,
        (width >> 8) as u8,
        width as u8,
        3,
        1,
        0x22,
        0,
        2,
        0x11,
        1,
        3,
        0x11,
        1,
    ]);

    write_dht(&mut bw.out, 0x00, &DC_LUM_BITS, &DC_LUM_VALS);
    write_dht(&mut bw.out, 0x10, &AC_LUM_BITS, &AC_LUM_VALS);
    write_dht(&mut bw.out, 0x01, &DC_CHR_BITS, &DC_CHR_VALS);
    write_dht(&mut bw.out, 0x11, &AC_CHR_BITS, &AC_CHR_VALS);

    bw.out.extend_from_slice(&[
        0xFF, 0xDA, 0x00, 12, 3, 1, 0x00, 2, 0x11, 3, 0x11, 0x00, 63, 0x00,
    ]);

    let mut prev_y = 0i32;
    let mut prev_cb = 0i32;
    let mut prev_cr = 0i32;
    let row_stride = w * 3;
    for by in (0..h).step_by(16) {
        let y_full = by + 16 <= h;
        for bx in (0..w).step_by(16) {
            let interior = y_full && bx + 16 <= w;
            encode_mcu_420(
                bgr,
                row_stride,
                w,
                h,
                bx,
                by,
                interior,
                &lum_recip,
                &chr_recip,
                tables,
                &mut prev_y,
                &mut prev_cb,
                &mut prev_cr,
                &mut bw,
            );
        }
    }

    bw.flush_stuffed();
    bw.out.extend_from_slice(&[0xFF, 0xD9]);
    Ok(bw.out)
}

pub fn encode_bgr_data_url(
    bgr: &[u8],
    width: u32,
    height: u32,
    quality: u8,
) -> Result<String, String> {
    let jpeg = encode_bgr_jpeg(bgr, width, height, quality)?;
    Ok(format!("data:image/jpeg;base64,{}", BASE64.encode(jpeg)))
}
