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
    stage: [u8; 1028],
    sp: usize,
    acc: u64,
    bits: u32,
}

impl BitWriter {
    fn with_capacity(cap: usize) -> Self {
        Self {
            out: Vec::with_capacity(cap),
            stage: [0u8; 1028],
            sp: 0,
            acc: 0,
            bits: 0,
        }
    }

    #[inline(always)]
    fn flush_stage(&mut self) {
        if self.sp > 0 {
            self.out.extend_from_slice(&self.stage[..self.sp]);
            self.sp = 0;
        }
    }

    #[cold]
    #[inline(never)]
    fn stuff_u32(stage: &mut [u8; 1028], mut sp: usize, w: u32) -> usize {
        for b in w.to_be_bytes() {
            stage[sp] = b;
            sp += 1;
            if b == 0xFF {
                stage[sp] = 0x00;
                sp += 1;
            }
        }
        sp
    }

    #[inline(always)]
    fn emit_u32_stage(stage: &mut [u8; 1028], sp: &mut usize, acc: u64, bits: &mut u32) {
        *bits -= 32;
        let w = (acc >> *bits) as u32;
        let nw = !w;
        if (nw.wrapping_sub(0x0101_0101) & !nw & 0x8080_8080) == 0 {
            let p = *sp & 1023;
            stage[p..p + 4].copy_from_slice(&w.to_be_bytes());
            *sp = p + 4;
        } else {
            *sp = Self::stuff_u32(stage, *sp, w);
        }
    }

    fn flush_stuffed(&mut self) {
        self.flush_stage();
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

#[cfg(test)]
const FIX_0_298631336: i32 = 2446;
#[cfg(test)]
const FIX_0_390180644: i32 = 3196;
#[cfg(test)]
const FIX_0_541196100: i32 = 4433;
#[cfg(test)]
const FIX_0_765366865: i32 = 6270;
#[cfg(test)]
const FIX_0_899976223: i32 = 7373;
#[cfg(test)]
const FIX_1_175875602: i32 = 9633;
#[cfg(test)]
const FIX_1_501321110: i32 = 12299;
#[cfg(test)]
const FIX_1_847759065: i32 = 15137;
#[cfg(test)]
const FIX_1_961570560: i32 = 16069;
#[cfg(test)]
const FIX_2_053119869: i32 = 16819;
#[cfg(test)]
const FIX_2_562915447: i32 = 20995;
#[cfg(test)]
const FIX_3_072711026: i32 = 25172;
#[cfg(test)]
const PASS1_BITS: u32 = 2;
#[cfg(test)]
const CONST_BITS: u32 = 13;

#[cfg(test)]
#[inline(always)]
fn descale_i32(x: i32, n: u32) -> i32 {
    (x + (1 << (n - 1))) >> n
}

/// Exact integer IJG Loeffler 8x8 forward DCT (outputs `8 * orthonormal_2d_dct`, test-verified).
#[cfg(test)]
#[inline]
pub(crate) fn jfdctint_2d(data: &mut [i32; 64]) {
    for row in data.chunks_exact_mut(8) {
        let tmp0 = row[0] + row[7];
        let tmp7 = row[0] - row[7];
        let tmp1 = row[1] + row[6];
        let tmp6 = row[1] - row[6];
        let tmp2 = row[2] + row[5];
        let tmp5 = row[2] - row[5];
        let tmp3 = row[3] + row[4];
        let tmp4 = row[3] - row[4];

        let tmp10 = tmp0 + tmp3;
        let tmp13 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp12 = tmp1 - tmp2;

        row[0] = (tmp10 + tmp11) << PASS1_BITS;
        row[4] = (tmp10 - tmp11) << PASS1_BITS;
        let z1 = (tmp12 + tmp13) * FIX_0_541196100;
        row[2] = descale_i32(z1 + tmp13 * FIX_0_765366865, CONST_BITS - PASS1_BITS);
        row[6] = descale_i32(z1 - tmp12 * FIX_1_847759065, CONST_BITS - PASS1_BITS);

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

        row[7] = descale_i32(t4 + z1s + z4, CONST_BITS - PASS1_BITS);
        row[5] = descale_i32(t5 + z2s + z3, CONST_BITS - PASS1_BITS);
        row[3] = descale_i32(t6 + z2s + z4, CONST_BITS - PASS1_BITS);
        row[1] = descale_i32(t7 + z1s + z3, CONST_BITS - PASS1_BITS);
    }

    let (r0, rest) = data.split_at_mut(8);
    let (r1, rest) = rest.split_at_mut(8);
    let (r2, rest) = rest.split_at_mut(8);
    let (r3, rest) = rest.split_at_mut(8);
    let (r4, rest) = rest.split_at_mut(8);
    let (r5, rest) = rest.split_at_mut(8);
    let (r6, r7) = rest.split_at_mut(8);
    for col in 0..8 {
        let tmp0 = r0[col] + r7[col];
        let tmp7 = r0[col] - r7[col];
        let tmp1 = r1[col] + r6[col];
        let tmp6 = r1[col] - r6[col];
        let tmp2 = r2[col] + r5[col];
        let tmp5 = r2[col] - r5[col];
        let tmp3 = r3[col] + r4[col];
        let tmp4 = r3[col] - r4[col];

        let tmp10 = tmp0 + tmp3;
        let tmp13 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp12 = tmp1 - tmp2;

        r0[col] = descale_i32(tmp10 + tmp11, PASS1_BITS);
        r4[col] = descale_i32(tmp10 - tmp11, PASS1_BITS);
        let z1 = (tmp12 + tmp13) * FIX_0_541196100;
        r2[col] = descale_i32(z1 + tmp13 * FIX_0_765366865, CONST_BITS + PASS1_BITS);
        r6[col] = descale_i32(z1 - tmp12 * FIX_1_847759065, CONST_BITS + PASS1_BITS);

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

        r7[col] = descale_i32(t4 + z1s + z4, CONST_BITS + PASS1_BITS);
        r5[col] = descale_i32(t5 + z2s + z3, CONST_BITS + PASS1_BITS);
        r3[col] = descale_i32(t6 + z2s + z4, CONST_BITS + PASS1_BITS);
        r1[col] = descale_i32(t7 + z1s + z3, CONST_BITS + PASS1_BITS);
    }
}

/// IJG AAN float scale factors: `s[0]=1`, `s[k]=sqrt(2)*cos(k*pi/16)`.
const AAN_SCALE: [f32; 8] = [
    1.0,
    1.387_039_8,
    1.306_563,
    1.175_875_7,
    1.0,
    0.785_694_96,
    0.541_196_1,
    0.275_899_38,
];

#[inline(always)]
fn transpose_8x8_rows(src: &[[f32; 8]; 8]) -> [[f32; 8]; 8] {
    let mut dst = [[0.0_f32; 8]; 8];
    for r in 0..8 {
        for c in 0..8 {
            dst[c][r] = src[r][c];
        }
    }
    dst
}

/// 5-multiply AAN 1D forward DCT over 8 fixed `[f32; 8]` rows (guaranteed 8-wide AVX2 / dual-NEON SIMD).
#[inline(always)]
fn aan_dct_cols_8x8_rows(rows: &mut [[f32; 8]; 8]) {
    const C6: f32 = 0.382_683_43;
    const C2_M_C6: f32 = 0.541_196_1;
    const C4: f32 = 0.707_106_77;
    const C2_P_C6: f32 = 1.306_563;

    let [r0, r1, r2, r3, r4, r5, r6, r7] = *rows;
    let mut o0 = [0.0_f32; 8];
    let mut o1 = [0.0_f32; 8];
    let mut o2 = [0.0_f32; 8];
    let mut o3 = [0.0_f32; 8];
    let mut o4 = [0.0_f32; 8];
    let mut o5 = [0.0_f32; 8];
    let mut o6 = [0.0_f32; 8];
    let mut o7 = [0.0_f32; 8];

    for c in 0..8 {
        let tmp0 = r0[c] + r7[c];
        let tmp7 = r0[c] - r7[c];
        let tmp1 = r1[c] + r6[c];
        let tmp6 = r1[c] - r6[c];
        let tmp2 = r2[c] + r5[c];
        let tmp5 = r2[c] - r5[c];
        let tmp3 = r3[c] + r4[c];
        let tmp4 = r3[c] - r4[c];

        let tmp10 = tmp0 + tmp3;
        let tmp13 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp12 = tmp1 - tmp2;

        o0[c] = tmp10 + tmp11;
        o4[c] = tmp10 - tmp11;
        let z1 = (tmp12 + tmp13) * C4;
        o2[c] = tmp13 + z1;
        o6[c] = tmp13 - z1;

        let p10 = tmp4 + tmp5;
        let p11 = tmp5 + tmp6;
        let p12 = tmp6 + tmp7;
        let z5 = (p10 - p12) * C6;
        let z2 = C2_M_C6 * p10 + z5;
        let z4 = C2_P_C6 * p12 + z5;
        let z3 = p11 * C4;
        let z11 = tmp7 + z3;
        let z13 = tmp7 - z3;

        o5[c] = z13 + z2;
        o3[c] = z13 - z2;
        o1[c] = z11 + z4;
        o7[c] = z11 - z4;
    }
    *rows = [o0, o1, o2, o3, o4, o5, o6, o7];
}

/// Build 64-bit nonzero AC mask in transposed zigzag order with compile-time constant indices
/// (zero runtime bounds checks, zero `ZIGZAG_T` memory loads).
#[inline(always)]
fn build_nz_mask_t(q: &[i32; 64]) -> u64 {
    #[inline(always)]
    fn byte_mask(q: &[i32; 64], idx: [usize; 8]) -> u8 {
        (u8::from(q[idx[0]] != 0))
            | (u8::from(q[idx[1]] != 0) << 1)
            | (u8::from(q[idx[2]] != 0) << 2)
            | (u8::from(q[idx[3]] != 0) << 3)
            | (u8::from(q[idx[4]] != 0) << 4)
            | (u8::from(q[idx[5]] != 0) << 5)
            | (u8::from(q[idx[6]] != 0) << 6)
            | (u8::from(q[idx[7]] != 0) << 7)
    }
    let bytes = [
        byte_mask(q, [0, 8, 1, 2, 9, 16, 24, 17]),
        byte_mask(q, [10, 3, 4, 11, 18, 25, 32, 40]),
        byte_mask(q, [33, 26, 19, 12, 5, 6, 13, 20]),
        byte_mask(q, [27, 34, 41, 48, 56, 49, 42, 35]),
        byte_mask(q, [28, 21, 14, 7, 15, 22, 29, 36]),
        byte_mask(q, [43, 50, 57, 58, 51, 44, 37, 30]),
        byte_mask(q, [23, 31, 38, 45, 52, 59, 60, 53]),
        byte_mask(q, [46, 39, 47, 54, 61, 62, 55, 63]),
    ];
    u64::from_le_bytes(bytes) & !1u64
}

/// Transposed zigzag indices matching `Y^T = C (C X)^T` (eliminates 1st 8x8 transpose).
#[rustfmt::skip]
const ZIGZAG_T: [usize; 64] = [
     0,  8,  1,  2,  9, 16, 24, 17,
    10,  3,  4, 11, 18, 25, 32, 40,
    33, 26, 19, 12,  5,  6, 13, 20,
    27, 34, 41, 48, 56, 49, 42, 35,
    28, 21, 14,  7, 15, 22, 29, 36,
    43, 50, 57, 58, 51, 44, 37, 30,
    23, 31, 38, 45, 52, 59, 60, 53,
    46, 39, 47, 54, 61, 62, 55, 63,
];

fn build_aan_inv_quant_t(quant_nat: &[u8; 64]) -> [[f32; 8]; 8] {
    let mut out = [[0.0_f32; 8]; 8];
    for r in 0..8 {
        for c in 0..8 {
            // `trans[c][r]` holds coefficient `(r, c)` of standard DCT `Y`.
            out[c][r] =
                1.0 / (8.0 * AAN_SCALE[r] * AAN_SCALE[c] * (quant_nat[r * 8 + c] as f32));
        }
    }
    out
}

/// Exact IEEE-754 round-to-nearest-even `f32 -> i32` for `|x| <= 4_194_303` (1 FMA + 1 sub,
/// zero `rintf` libm calls and zero saturating `as i32` clamps, 100% SIMD-vectorizable).
#[inline(always)]
fn round_f32_to_i32_fast(x: f32) -> i32 {
    const MAGIC: f32 = 12_582_912.0; // 1.5 * 2^23 (0x4B40_0000)
    const MAGIC_BITS: i32 = 0x4B40_0000;
    ((x + MAGIC).to_bits() as i32).wrapping_sub(MAGIC_BITS)
}

#[cfg(test)]
pub(crate) fn aan_dct_2d_orthonormal(block: &[f32; 64]) -> [f32; 64] {
    let mut rows = [[0.0_f32; 8]; 8];
    for r in 0..8 {
        rows[r].copy_from_slice(&block[r * 8..r * 8 + 8]);
    }
    aan_dct_cols_8x8_rows(&mut rows);
    let mut trans = transpose_8x8_rows(&rows);
    aan_dct_cols_8x8_rows(&mut trans);
    let mut out = [0.0_f32; 64];
    for r in 0..8 {
        for c in 0..8 {
            out[r * 8 + c] = trans[c][r] / (8.0 * AAN_SCALE[r] * AAN_SCALE[c]);
        }
    }
    out
}

#[inline(never)]
fn encode_block(
    block: &mut [[f32; 8]; 8],
    inv_q_aan_t: &[[f32; 8]; 8],
    prev_dc: &mut i32,
    dc_huff: &HuffTable,
    ac_huff: &HuffTable,
    bw: &mut BitWriter,
) {
    // 2D AAN forward DCT producing Y^T = C * (C * X)^T with ONLY ONE 8x8 transpose.
    aan_dct_cols_8x8_rows(block);
    let mut trans = transpose_8x8_rows(block);
    aan_dct_cols_8x8_rows(&mut trans);

    // 8-wide SIMD FMA quantization + fast all-zero AC check.
    let mut q_t = [0i32; 64];
    let mut ac_or = [0i32; 8];
    for r in 0..8 {
        let tr = trans[r];
        let qr = inv_q_aan_t[r];
        let dst = &mut q_t[r * 8..r * 8 + 8];
        for c in 0..8 {
            let qv = round_f32_to_i32_fast(tr[c] * qr[c]);
            dst[c] = qv;
            ac_or[c] |= qv;
        }
    }
    let dc = q_t[0];
    let mut lane0_ac = 0i32;
    for r in 1..8 {
        lane0_ac |= q_t[r * 8];
    }
    let ac_any =
        lane0_ac | ac_or[1] | ac_or[2] | ac_or[3] | ac_or[4] | ac_or[5] | ac_or[6] | ac_or[7];

    // One block emits at most 64 * 27 bits * 2 (stuffing) = 432 B, so flushing at >= 512 B
    // guarantees zero buffer overflow inside the Huffman loop (`sp + 4 <= 947 < 1028`).
    if bw.sp >= 512 {
        bw.flush_stage();
    }
    let mut acc = bw.acc;
    let mut bits = bw.bits;
    let mut sp = bw.sp;
    let stage = &mut bw.stage;

    let diff = dc - *prev_dc;
    *prev_dc = dc;
    let (dc_cat, dc_bits) = if diff == 0 {
        (0u32, 0u32)
    } else {
        encode_vli_nonzero(diff)
    };
    let (dc_code, dc_len) = dc_huff.codes[dc_cat as usize];
    let dc_total = dc_len as u32 + dc_cat;
    acc = (acc << dc_total) | (((dc_code as u64) << dc_cat) | (dc_bits as u64));
    bits += dc_total;
    if bits >= 32 {
        BitWriter::emit_u32_stage(stage, &mut sp, acc, &mut bits);
    }

    if ac_any == 0 {
        let (eob_code, eob_len) = ac_huff.codes[0x00];
        acc = (acc << eob_len) | (eob_code as u64);
        bits += eob_len as u32;
        if bits >= 32 {
            BitWriter::emit_u32_stage(stage, &mut sp, acc, &mut bits);
        }
        bw.sp = sp;
        bw.acc = acc;
        bw.bits = bits;
        return;
    }

    // Build 64-bit nonzero mask with compile-time constant indices.
    let nz_mask = build_nz_mask_t(&q_t);

    let (zrl_code, zrl_len) = ac_huff.codes[0xF0];
    let mut rem = nz_mask;
    let mut last_idx = 0u32;
    while rem != 0 {
        let z = rem.trailing_zeros();
        rem &= rem - 1;
        let mut zeroes = z - last_idx - 1;
        last_idx = z;
        while zeroes >= 16 {
            acc = (acc << zrl_len) | (zrl_code as u64);
            bits += zrl_len as u32;
            if bits >= 32 {
                BitWriter::emit_u32_stage(stage, &mut sp, acc, &mut bits);
            }
            zeroes -= 16;
        }
        let qv = q_t[ZIGZAG_T[(z & 63) as usize] & 63];
        let (cat, vli_bits) = encode_vli_nonzero(qv);
        let sym = (((zeroes << 4) | cat) & 0xFF) as usize;
        let (c, l) = ac_huff.codes[sym];
        let total = l as u32 + cat;
        acc = (acc << total) | (((c as u64) << cat) | (vli_bits as u64));
        bits += total;
        if bits >= 32 {
            BitWriter::emit_u32_stage(stage, &mut sp, acc, &mut bits);
        }
    }
    if last_idx < 63 {
        let (eob_code, eob_len) = ac_huff.codes[0x00];
        acc = (acc << eob_len) | (eob_code as u64);
        bits += eob_len as u32;
        if bits >= 32 {
            BitWriter::emit_u32_stage(stage, &mut sp, acc, &mut bits);
        }
    }

    bw.sp = sp;
    bw.acc = acc;
    bw.bits = bits;
}

#[inline(always)]
fn encode_vli_nonzero(val: i32) -> (u32, u32) {
    let mask = val >> 31;
    let abs_v = (((val ^ mask) - mask) as u32) | 1;
    let cat = 32 - abs_v.leading_zeros();
    let bits = ((val + mask) as u32) & ((1u32 << cat) - 1);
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

#[inline(always)]
fn rgb_y_f32(b: f32, g: f32, r: f32) -> f32 {
    0.299 * r + 0.587 * g + 0.114 * b - 128.0
}

#[inline(always)]
fn rgb_cb_cr_f32(b4: f32, g4: f32, r4: f32) -> (f32, f32) {
    let cb = -0.042_183_75 * r4 - 0.082_816_25 * g4 + 0.125 * b4;
    let cr = 0.125 * r4 - 0.104_672_25 * g4 - 0.020_327_75 * b4;
    (cb, cr)
}

struct McuScratch {
    y00: [[f32; 8]; 8],
    y01: [[f32; 8]; 8],
    y10: [[f32; 8]; 8],
    y11: [[f32; 8]; 8],
    cb: [[f32; 8]; 8],
    cr: [[f32; 8]; 8],
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn fill_half_interior(
    bgr: &[u8],
    row_stride: usize,
    y_base: usize,
    bx_off: usize,
    yl: &mut [[f32; 8]; 8],
    yr: &mut [[f32; 8]; 8],
    cb_half: &mut [[f32; 8]],
    cr_half: &mut [[f32; 8]],
) {
    for cy4 in 0..4usize {
        let r0_off = (y_base + cy4 * 2) * row_stride + bx_off;
        let r1_off = r0_off + row_stride;
        let row0 = &bgr[r0_off..r0_off + 48];
        let row1 = &bgr[r1_off..r1_off + 48];

        let mut b0 = [0.0_f32; 16];
        let mut g0 = [0.0_f32; 16];
        let mut r0 = [0.0_f32; 16];
        let mut b1 = [0.0_f32; 16];
        let mut g1 = [0.0_f32; 16];
        let mut r1 = [0.0_f32; 16];
        for k in 0..16 {
            b0[k] = row0[k * 3] as f32;
            g0[k] = row0[k * 3 + 1] as f32;
            r0[k] = row0[k * 3 + 2] as f32;
            b1[k] = row1[k * 3] as f32;
            g1[k] = row1[k * 3 + 1] as f32;
            r1[k] = row1[k * 3 + 2] as f32;
        }
        let y_even = cy4 * 2;
        let y_odd = y_even + 1;
        for k in 0..8 {
            yl[y_even][k] = 0.299 * r0[k] + 0.587 * g0[k] + 0.114 * b0[k] - 128.0;
            yr[y_even][k] = 0.299 * r0[k + 8] + 0.587 * g0[k + 8] + 0.114 * b0[k + 8] - 128.0;
            yl[y_odd][k] = 0.299 * r1[k] + 0.587 * g1[k] + 0.114 * b1[k] - 128.0;
            yr[y_odd][k] = 0.299 * r1[k + 8] + 0.587 * g1[k + 8] + 0.114 * b1[k + 8] - 128.0;
        }
        let cb_dst = &mut cb_half[cy4];
        let cr_dst = &mut cr_half[cy4];
        for k in 0..8 {
            let j = k * 2;
            let b4 = b0[j] + b0[j + 1] + b1[j] + b1[j + 1];
            let g4 = g0[j] + g0[j + 1] + g1[j] + g1[j + 1];
            let r4 = r0[j] + r0[j + 1] + r1[j] + r1[j + 1];
            cb_dst[k] = -0.042_183_75 * r4 - 0.082_816_25 * g4 + 0.125 * b4;
            cr_dst[k] = 0.125 * r4 - 0.104_672_25 * g4 - 0.020_327_75 * b4;
        }
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn fill_mcu_edge(
    bgr: &[u8],
    row_stride: usize,
    w: usize,
    h: usize,
    bx: usize,
    by: usize,
    mcu: &mut McuScratch,
) {
    let px_rgb = |sy: usize, sx: usize| -> (f32, f32, f32) {
        let off = sy.min(h - 1) * row_stride + sx.min(w - 1) * 3;
        (bgr[off] as f32, bgr[off + 1] as f32, bgr[off + 2] as f32)
    };
    for half_y in 0..2usize {
        let y_base = by + half_y * 8;
        let c_row_base = half_y * 4;
        let (yl, yr) = if half_y == 0 {
            (&mut mcu.y00, &mut mcu.y01)
        } else {
            (&mut mcu.y10, &mut mcu.y11)
        };
        for cy4 in 0..4usize {
            let py0 = y_base + cy4 * 2;
            let py1 = py0 + 1;
            let yr0 = cy4 * 2;
            let yr1 = yr0 + 1;
            let cr_idx = c_row_base + cy4;
            for cx4 in 0..4usize {
                let px0 = bx + cx4 * 2;
                let (b00, g00, r00) = px_rgb(py0, px0);
                let (b01, g01, r01) = px_rgb(py0, px0 + 1);
                let (b10, g10, r10) = px_rgb(py1, px0);
                let (b11, g11, r11) = px_rgb(py1, px0 + 1);
                let yx = cx4 * 2;
                yl[yr0][yx] = rgb_y_f32(b00, g00, r00);
                yl[yr0][yx + 1] = rgb_y_f32(b01, g01, r01);
                yl[yr1][yx] = rgb_y_f32(b10, g10, r10);
                yl[yr1][yx + 1] = rgb_y_f32(b11, g11, r11);
                let (cb, cr) = rgb_cb_cr_f32(
                    b00 + b01 + b10 + b11,
                    g00 + g01 + g10 + g11,
                    r00 + r01 + r10 + r11,
                );
                mcu.cb[cr_idx][cx4] = cb;
                mcu.cr[cr_idx][cx4] = cr;
            }
            for cx4 in 0..4usize {
                let px0 = bx + 8 + cx4 * 2;
                let (b00, g00, r00) = px_rgb(py0, px0);
                let (b01, g01, r01) = px_rgb(py0, px0 + 1);
                let (b10, g10, r10) = px_rgb(py1, px0);
                let (b11, g11, r11) = px_rgb(py1, px0 + 1);
                let yx = cx4 * 2;
                yr[yr0][yx] = rgb_y_f32(b00, g00, r00);
                yr[yr0][yx + 1] = rgb_y_f32(b01, g01, r01);
                yr[yr1][yx] = rgb_y_f32(b10, g10, r10);
                yr[yr1][yx + 1] = rgb_y_f32(b11, g11, r11);
                let (cb, cr) = rgb_cb_cr_f32(
                    b00 + b01 + b10 + b11,
                    g00 + g01 + g10 + g11,
                    r00 + r01 + r10 + r11,
                );
                mcu.cb[cr_idx][4 + cx4] = cb;
                mcu.cr[cr_idx][4 + cx4] = cr;
            }
        }
    }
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
    mcu: &mut McuScratch,
    lum_inv_q: &[[f32; 8]; 8],
    chr_inv_q: &[[f32; 8]; 8],
    tables: &JpegTables,
    prev_y: &mut i32,
    prev_cb: &mut i32,
    prev_cr: &mut i32,
    bw: &mut BitWriter,
) {
    if interior {
        let bx_off = bx * 3;
        fill_half_interior(
            bgr,
            row_stride,
            by,
            bx_off,
            &mut mcu.y00,
            &mut mcu.y01,
            &mut mcu.cb[..4],
            &mut mcu.cr[..4],
        );
        fill_half_interior(
            bgr,
            row_stride,
            by + 8,
            bx_off,
            &mut mcu.y10,
            &mut mcu.y11,
            &mut mcu.cb[4..],
            &mut mcu.cr[4..],
        );
    } else {
        fill_mcu_edge(bgr, row_stride, w, h, bx, by, mcu);
    }

    encode_block(
        &mut mcu.y00,
        lum_inv_q,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut mcu.y01,
        lum_inv_q,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut mcu.y10,
        lum_inv_q,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut mcu.y11,
        lum_inv_q,
        prev_y,
        &tables.dc_lum,
        &tables.ac_lum,
        bw,
    );
    encode_block(
        &mut mcu.cb,
        chr_inv_q,
        prev_cb,
        &tables.dc_chr,
        &tables.ac_chr,
        bw,
    );
    encode_block(
        &mut mcu.cr,
        chr_inv_q,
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
    let lum_inv_q = build_aan_inv_quant_t(&lum_q);
    let chr_inv_q = build_aan_inv_quant_t(&chr_q);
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
    let mut mcu = McuScratch {
        y00: [[0.0; 8]; 8],
        y01: [[0.0; 8]; 8],
        y10: [[0.0; 8]; 8],
        y11: [[0.0; 8]; 8],
        cb: [[0.0; 8]; 8],
        cr: [[0.0; 8]; 8],
    };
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
                &mut mcu,
                &lum_inv_q,
                &chr_inv_q,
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

#[cfg(test)]
#[test]
fn round_f32_to_i32_fast_exact_ties_even() {
    for half in -4096..=4096 {
        let x = half as f32 * 0.5;
        assert_eq!(round_f32_to_i32_fast(x), x.round_ties_even() as i32, "x={x}");
    }
    for k in -2000..=2000 {
        let x = k as f32 * 0.37;
        assert_eq!(round_f32_to_i32_fast(x), x.round_ties_even() as i32, "x={x}");
    }
}
