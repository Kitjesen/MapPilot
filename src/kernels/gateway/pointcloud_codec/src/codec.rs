#![forbid(unsafe_code)]
//! Pure-Rust PCLD v1/v2 binary wire encoder and decoder.

pub const PCLD_MAGIC: [u8; 4] = *b"PCLD";
pub const PCLD_VERSION_V1: u8 = 1;
pub const PCLD_VERSION_V2: u8 = 2;
pub const PCLD_FLAG_HAS_COLOR: u8 = 0x01;
pub const PCLD_MAX_STREAM_CODE: u8 = 3;
pub const PCLD_V1_HEADER_SIZE: usize = 28;
pub const PCLD_V2_HEADER_BASE_SIZE: usize = 48;

/// Decoded header metadata for PCLD v1 and v2 frames (296 bytes, zero implicit padding).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtPointCloudHeader {
    pub version: u8,
    pub flags: u8,
    pub stream_code: u8,
    pub frame_id_len: u8,
    pub count: u32,
    pub scale: f32,
    pub origin_x: f32,
    pub origin_y: f32,
    pub origin_z: f32,
    pub epoch: u32,
    pub sequence: u32,
    pub stamp_s: f64,
    pub frame_id: [u8; 256],
}

impl Default for LtPointCloudHeader {
    fn default() -> Self {
        Self {
            version: 0,
            flags: 0,
            stream_code: 0,
            frame_id_len: 0,
            count: 0,
            scale: 0.0,
            origin_x: 0.0,
            origin_y: 0.0,
            origin_z: 0.0,
            epoch: 0,
            sequence: 0,
            stamp_s: 0.0,
            frame_id: [0u8; 256],
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EncodePlan {
    pub total_len: usize,
    pub header_size: usize,
    pub ox: f64,
    pub oy: f64,
    pub oz: f64,
    pub effective_scale: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct DecodedLayout {
    pub header: LtPointCloudHeader,
    pub payload_offset: usize,
    pub pos_bytes: usize,
    pub color_bytes: usize,
}

#[inline]
pub fn write_v1_header(
    dst: &mut [u8],
    flags: u8,
    count: u32,
    scale: f32,
    ox: f32,
    oy: f32,
    oz: f32,
) {
    dst[0..4].copy_from_slice(&PCLD_MAGIC);
    dst[4] = PCLD_VERSION_V1;
    dst[5] = flags;
    dst[6..8].copy_from_slice(&0u16.to_le_bytes());
    dst[8..12].copy_from_slice(&count.to_le_bytes());
    dst[12..16].copy_from_slice(&scale.to_le_bytes());
    dst[16..20].copy_from_slice(&ox.to_le_bytes());
    dst[20..24].copy_from_slice(&oy.to_le_bytes());
    dst[24..28].copy_from_slice(&oz.to_le_bytes());
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn write_v2_header(
    dst: &mut [u8],
    flags: u8,
    header_size: u16,
    count: u32,
    scale: f32,
    ox: f32,
    oy: f32,
    oz: f32,
    epoch: u32,
    sequence: u32,
    stamp_s: f64,
    stream_code: u8,
    frame_id_bytes: &[u8],
) {
    let fid_len = frame_id_bytes.len();
    dst[0..4].copy_from_slice(&PCLD_MAGIC);
    dst[4] = PCLD_VERSION_V2;
    dst[5] = flags;
    dst[6..8].copy_from_slice(&header_size.to_le_bytes());
    dst[8..12].copy_from_slice(&count.to_le_bytes());
    dst[12..16].copy_from_slice(&scale.to_le_bytes());
    dst[16..20].copy_from_slice(&ox.to_le_bytes());
    dst[20..24].copy_from_slice(&oy.to_le_bytes());
    dst[24..28].copy_from_slice(&oz.to_le_bytes());
    dst[28..32].copy_from_slice(&epoch.to_le_bytes());
    dst[32..36].copy_from_slice(&sequence.to_le_bytes());
    dst[36..44].copy_from_slice(&stamp_s.to_le_bytes());
    dst[44] = stream_code;
    dst[45] = fid_len as u8;
    dst[46..48].copy_from_slice(&0u16.to_le_bytes());
    if fid_len > 0 {
        dst[PCLD_V2_HEADER_BASE_SIZE..PCLD_V2_HEADER_BASE_SIZE + fid_len]
            .copy_from_slice(frame_id_bytes);
    }
    if (fid_len & 1) != 0 {
        dst[PCLD_V2_HEADER_BASE_SIZE + fid_len] = 0;
    }
}

#[inline(always)]
fn nonfinite_mask_f32(v: f32) -> u32 {
    (v.to_bits() & 0x7f80_0000).wrapping_add(0x0080_0000)
}

pub fn compute_bounds_and_scale(xyz: &[f32], min_scale: f64) -> Result<(f64, f64, f64, f64), i32> {
    let x0 = xyz[0];
    let y0 = xyz[1];
    let z0 = xyz[2];
    if !x0.is_finite() || !y0.is_finite() || !z0.is_finite() {
        return Err(-5);
    }

    let mut min_x = [x0; 4];
    let mut max_x = [x0; 4];
    let mut min_y = [y0; 4];
    let mut max_y = [y0; 4];
    let mut min_z = [z0; 4];
    let mut max_z = [z0; 4];
    let mut bad = [0u32; 4];

    let chunks = xyz.chunks_exact(12);
    let rem = chunks.remainder();
    for c in chunks {
        let xs = [c[0], c[3], c[6], c[9]];
        let ys = [c[1], c[4], c[7], c[10]];
        let zs = [c[2], c[5], c[8], c[11]];
        for k in 0..4 {
            let x = xs[k];
            let y = ys[k];
            let z = zs[k];
            bad[k] |= nonfinite_mask_f32(x) | nonfinite_mask_f32(y) | nonfinite_mask_f32(z);
            if x < min_x[k] {
                min_x[k] = x;
            }
            if x > max_x[k] {
                max_x[k] = x;
            }
            if y < min_y[k] {
                min_y[k] = y;
            }
            if y > max_y[k] {
                max_y[k] = y;
            }
            if z < min_z[k] {
                min_z[k] = z;
            }
            if z > max_z[k] {
                max_z[k] = z;
            }
        }
    }

    let mut r_min_x = min_x[0];
    let mut r_max_x = max_x[0];
    let mut r_min_y = min_y[0];
    let mut r_max_y = max_y[0];
    let mut r_min_z = min_z[0];
    let mut r_max_z = max_z[0];
    let mut bad_all = bad[0] | bad[1] | bad[2] | bad[3];
    for k in 1..4 {
        if min_x[k] < r_min_x {
            r_min_x = min_x[k];
        }
        if max_x[k] > r_max_x {
            r_max_x = max_x[k];
        }
        if min_y[k] < r_min_y {
            r_min_y = min_y[k];
        }
        if max_y[k] > r_max_y {
            r_max_y = max_y[k];
        }
        if min_z[k] < r_min_z {
            r_min_z = min_z[k];
        }
        if max_z[k] > r_max_z {
            r_max_z = max_z[k];
        }
    }
    for pt in rem.chunks_exact(3) {
        let x = pt[0];
        let y = pt[1];
        let z = pt[2];
        bad_all |= nonfinite_mask_f32(x) | nonfinite_mask_f32(y) | nonfinite_mask_f32(z);
        if x < r_min_x {
            r_min_x = x;
        }
        if x > r_max_x {
            r_max_x = x;
        }
        if y < r_min_y {
            r_min_y = y;
        }
        if y > r_max_y {
            r_max_y = y;
        }
        if z < r_min_z {
            r_min_z = z;
        }
        if z > r_max_z {
            r_max_z = z;
        }
    }
    if (bad_all & 0x8000_0000) != 0 {
        return Err(-5);
    }

    let bmin_x = r_min_x as f64;
    let bmin_y = r_min_y as f64;
    let bmin_z = r_min_z as f64;
    let hx = ((r_max_x as f64) - bmin_x) * 0.5;
    let hy = ((r_max_y as f64) - bmin_y) * 0.5;
    let hz = ((r_max_z as f64) - bmin_z) * 0.5;
    let ox = bmin_x + hx;
    let oy = bmin_y + hy;
    let oz = bmin_z + hz;
    let half_extent = hx.max(hy.max(hz));
    let effective_scale = min_scale.max(half_extent / 32766.0);
    Ok((ox, oy, oz, effective_scale))
}

#[inline]
fn round_i16_ties_even(v: f64) -> Option<i16> {
    // IEEE-754 ties-to-even without libm calls: adding 1.5 * 2^52 aligns unit LSB
    // to bit 0 with constant exponent across [-32768.5, 32767.5).
    const MAGIC: f64 = 6_755_399_441_055_744.0;
    if (-32768.5..32767.5).contains(&v) {
        Some((v + MAGIC).to_bits() as i32 as i16)
    } else {
        None
    }
}

pub fn quantize_positions(
    xyz: &[f32],
    ox: f64,
    oy: f64,
    oz: f64,
    effective_scale: f64,
    pos_dst: &mut [u8],
) -> Result<(), i32> {
    let inv_scale = 1.0 / effective_scale;
    if !inv_scale.is_finite() {
        return Err(-6);
    }
    const MAGIC: f64 = 6_755_399_441_055_744.0;
    const MIN_BITS: u64 = 0x4337_ffff_ffff_8000;

    let n_pts = (xyz.len() / 3).min(pos_dst.len() / 6);
    let n4 = n_pts / 4;
    let bulk_in = &xyz[..n4 * 12];
    let bulk_out = &mut pos_dst[..n4 * 24];
    let offs: [f64; 12] = [ox, oy, oz, ox, oy, oz, ox, oy, oz, ox, oy, oz];

    let mut bad0 = 0u64;
    let mut bad1 = 0u64;
    for (in12, dst24) in bulk_in.chunks_exact(12).zip(bulk_out.chunks_exact_mut(24)) {
        let mut us = [0u64; 12];
        for k in 0..12 {
            let v = ((in12[k] as f64) - offs[k]) * inv_scale;
            us[k] = (v + MAGIC).to_bits();
        }
        // Any value outside [-32768.5, 32767.5) (including NaN/Inf) yields non-zero bits 16..63.
        for k in (0..12).step_by(2) {
            bad0 |= us[k].wrapping_sub(MIN_BITS);
            bad1 |= us[k + 1].wrapping_sub(MIN_BITS);
        }
        let w0 = (us[0] & 0xffff)
            | ((us[1] & 0xffff) << 16)
            | ((us[2] & 0xffff) << 32)
            | ((us[3] & 0xffff) << 48);
        let w1 = (us[4] & 0xffff)
            | ((us[5] & 0xffff) << 16)
            | ((us[6] & 0xffff) << 32)
            | ((us[7] & 0xffff) << 48);
        let w2 = (us[8] & 0xffff)
            | ((us[9] & 0xffff) << 16)
            | ((us[10] & 0xffff) << 32)
            | ((us[11] & 0xffff) << 48);
        dst24[0..8].copy_from_slice(&w0.to_le_bytes());
        dst24[8..16].copy_from_slice(&w1.to_le_bytes());
        dst24[16..24].copy_from_slice(&w2.to_le_bytes());
    }
    if ((bad0 | bad1) >> 16) != 0 {
        return Err(-6);
    }

    for (pt, dst6) in xyz[n4 * 12..n_pts * 3]
        .chunks_exact(3)
        .zip(pos_dst[n4 * 24..n_pts * 6].chunks_exact_mut(6))
    {
        let vx = ((pt[0] as f64) - ox) * inv_scale;
        let vy = ((pt[1] as f64) - oy) * inv_scale;
        let vz = ((pt[2] as f64) - oz) * inv_scale;
        let (Some(qx), Some(qy), Some(qz)) = (
            round_i16_ties_even(vx),
            round_i16_ties_even(vy),
            round_i16_ties_even(vz),
        ) else {
            return Err(-6);
        };
        dst6[0..2].copy_from_slice(&qx.to_le_bytes());
        dst6[2..4].copy_from_slice(&qy.to_le_bytes());
        dst6[4..6].copy_from_slice(&qz.to_le_bytes());
    }
    Ok(())
}

pub fn plan_v1_encode(
    xyz: &[f32],
    count: u32,
    scale: f64,
    with_colors: bool,
) -> Result<EncodePlan, i32> {
    if !(scale > 0.0) || !scale.is_finite() {
        return Err(-3);
    }
    let count_usize = count as usize;
    let bytes_per_pt = if with_colors { 9usize } else { 6usize };
    let payload_len = count_usize.checked_mul(bytes_per_pt).ok_or(-4)?;
    let total_len = PCLD_V1_HEADER_SIZE.checked_add(payload_len).ok_or(-4)?;
    if count == 0 {
        return Ok(EncodePlan {
            total_len,
            header_size: PCLD_V1_HEADER_SIZE,
            ox: 0.0,
            oy: 0.0,
            oz: 0.0,
            effective_scale: 1.0,
        });
    }
    let (ox, oy, oz, effective_scale) = compute_bounds_and_scale(xyz, scale)?;
    Ok(EncodePlan {
        total_len,
        header_size: PCLD_V1_HEADER_SIZE,
        ox,
        oy,
        oz,
        effective_scale,
    })
}

pub fn encode_v1_into(
    buf: &mut [u8],
    xyz: &[f32],
    count: u32,
    colors: Option<&[u8]>,
    plan: &EncodePlan,
) -> Result<(), i32> {
    if count == 0 {
        write_v1_header(buf, 0, 0, 1.0, 0.0, 0.0, 0.0);
        return Ok(());
    }
    let flags = if colors.is_some() {
        PCLD_FLAG_HAS_COLOR
    } else {
        0
    };
    write_v1_header(
        buf,
        flags,
        count,
        plan.effective_scale as f32,
        plan.ox as f32,
        plan.oy as f32,
        plan.oz as f32,
    );
    let pos_bytes = (count as usize) * 6;
    quantize_positions(
        xyz,
        plan.ox,
        plan.oy,
        plan.oz,
        plan.effective_scale,
        &mut buf[PCLD_V1_HEADER_SIZE..PCLD_V1_HEADER_SIZE + pos_bytes],
    )?;
    if let Some(rgb) = colors {
        let color_offset = PCLD_V1_HEADER_SIZE + pos_bytes;
        buf[color_offset..color_offset + rgb.len()].copy_from_slice(rgb);
    }
    Ok(())
}

pub fn plan_v2_encode(
    xyz: &[f32],
    count: u32,
    scale: f64,
    with_colors: bool,
    frame_id_len: u8,
    stamp_s: f64,
    stream_code: u8,
) -> Result<EncodePlan, i32> {
    if !(scale > 0.0)
        || !scale.is_finite()
        || !stamp_s.is_finite()
        || stream_code > PCLD_MAX_STREAM_CODE
    {
        return Err(-3);
    }
    let fid_len = frame_id_len as usize;
    let pad = fid_len & 1usize;
    let header_size = PCLD_V2_HEADER_BASE_SIZE + fid_len + pad;
    let count_usize = count as usize;
    let bytes_per_pt = if with_colors { 9usize } else { 6usize };
    let payload_len = count_usize.checked_mul(bytes_per_pt).ok_or(-4)?;
    let total_len = header_size.checked_add(payload_len).ok_or(-4)?;
    if count == 0 {
        return Ok(EncodePlan {
            total_len,
            header_size,
            ox: 0.0,
            oy: 0.0,
            oz: 0.0,
            effective_scale: 1.0,
        });
    }
    let (ox, oy, oz, effective_scale) = compute_bounds_and_scale(xyz, scale)?;
    Ok(EncodePlan {
        total_len,
        header_size,
        ox,
        oy,
        oz,
        effective_scale,
    })
}

#[allow(clippy::too_many_arguments)]
pub fn encode_v2_into(
    buf: &mut [u8],
    xyz: &[f32],
    count: u32,
    colors: Option<&[u8]>,
    frame_id_bytes: &[u8],
    epoch: u32,
    sequence: u32,
    stamp_s: f64,
    stream_code: u8,
    plan: &EncodePlan,
) -> Result<(), i32> {
    if count == 0 {
        write_v2_header(
            buf,
            0,
            plan.header_size as u16,
            0,
            1.0,
            0.0,
            0.0,
            0.0,
            epoch,
            sequence,
            stamp_s,
            stream_code,
            frame_id_bytes,
        );
        return Ok(());
    }
    let flags = if colors.is_some() {
        PCLD_FLAG_HAS_COLOR
    } else {
        0
    };
    write_v2_header(
        buf,
        flags,
        plan.header_size as u16,
        count,
        plan.effective_scale as f32,
        plan.ox as f32,
        plan.oy as f32,
        plan.oz as f32,
        epoch,
        sequence,
        stamp_s,
        stream_code,
        frame_id_bytes,
    );
    let pos_bytes = (count as usize) * 6;
    quantize_positions(
        xyz,
        plan.ox,
        plan.oy,
        plan.oz,
        plan.effective_scale,
        &mut buf[plan.header_size..plan.header_size + pos_bytes],
    )?;
    if let Some(rgb) = colors {
        let color_offset = plan.header_size + pos_bytes;
        buf[color_offset..color_offset + rgb.len()].copy_from_slice(rgb);
    }
    Ok(())
}

pub fn parse_and_validate_frame(buf: &[u8]) -> Result<DecodedLayout, i32> {
    let data_len = buf.len();
    if data_len < PCLD_V1_HEADER_SIZE {
        return Err(-2);
    }
    if buf[0..4] != PCLD_MAGIC {
        return Err(-3);
    }
    let version = buf[4];
    if version != PCLD_VERSION_V1 && version != PCLD_VERSION_V2 {
        return Err(-4);
    }
    let flags = buf[5];
    if (flags & !PCLD_FLAG_HAS_COLOR) != 0 {
        return Err(-5);
    }
    let header_field = u16::from_le_bytes([buf[6], buf[7]]);
    let count = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
    let scale = f32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);
    let ox = f32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]);
    let oy = f32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]);
    let oz = f32::from_le_bytes([buf[24], buf[25], buf[26], buf[27]]);
    if !scale.is_finite()
        || !(scale > 0.0)
        || !ox.is_finite()
        || !oy.is_finite()
        || !oz.is_finite()
    {
        return Err(-6);
    }

    let mut hdr = LtPointCloudHeader {
        version,
        flags,
        stream_code: 0,
        frame_id_len: 0,
        count,
        scale,
        origin_x: ox,
        origin_y: oy,
        origin_z: oz,
        epoch: 0,
        sequence: 0,
        stamp_s: 0.0,
        frame_id: [0u8; 256],
    };

    let payload_offset = if version == PCLD_VERSION_V2 {
        if data_len < PCLD_V2_HEADER_BASE_SIZE {
            return Err(-2);
        }
        let header_size = header_field as usize;
        if header_size < PCLD_V2_HEADER_BASE_SIZE || header_size > data_len {
            return Err(-7);
        }
        let epoch = u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]);
        let sequence = u32::from_le_bytes([buf[32], buf[33], buf[34], buf[35]]);
        let stamp_s = f64::from_le_bytes([
            buf[36], buf[37], buf[38], buf[39], buf[40], buf[41], buf[42], buf[43],
        ]);
        let stream_code = buf[44];
        let fid_len = buf[45] as usize;
        let frame_end = PCLD_V2_HEADER_BASE_SIZE + fid_len;
        if frame_end > header_size || stream_code > PCLD_MAX_STREAM_CODE || !stamp_s.is_finite() {
            return Err(-7);
        }
        let fid_bytes = &buf[PCLD_V2_HEADER_BASE_SIZE..frame_end];
        if core::str::from_utf8(fid_bytes).is_err() {
            return Err(-8);
        }
        hdr.epoch = epoch;
        hdr.sequence = sequence;
        hdr.stamp_s = stamp_s;
        hdr.stream_code = stream_code;
        hdr.frame_id_len = fid_len as u8;
        hdr.frame_id[..fid_len].copy_from_slice(fid_bytes);
        header_size
    } else {
        if header_field != 0 {
            return Err(-5);
        }
        PCLD_V1_HEADER_SIZE
    };

    let count_usize = count as usize;
    let pos_bytes = count_usize.checked_mul(6).ok_or(-9)?;
    let has_color = (flags & PCLD_FLAG_HAS_COLOR) != 0;
    let color_bytes = if has_color {
        count_usize.checked_mul(3).ok_or(-9)?
    } else {
        0
    };
    let required_bytes = payload_offset
        .checked_add(pos_bytes)
        .and_then(|v| v.checked_add(color_bytes))
        .ok_or(-9)?;
    if required_bytes != data_len {
        return Err(-9);
    }

    Ok(DecodedLayout {
        header: hdr,
        payload_offset,
        pos_bytes,
        color_bytes,
    })
}

pub fn decode_payload(
    buf: &[u8],
    layout: &DecodedLayout,
    out_xyz: &mut [f32],
    out_rgb: Option<&mut [u8]>,
) {
    let hdr = &layout.header;
    let scale = hdr.scale;
    let ox = hdr.origin_x;
    let oy = hdr.origin_y;
    let oz = hdr.origin_z;
    let pos_in = &buf[layout.payload_offset..layout.payload_offset + layout.pos_bytes];
    let n_pts = (out_xyz.len() / 3).min(pos_in.len() / 6);
    let n4 = n_pts / 4;
    let offsets: [f32; 12] = [ox, oy, oz, ox, oy, oz, ox, oy, oz, ox, oy, oz];
    for (dst12, raw24) in out_xyz[..n4 * 12]
        .chunks_exact_mut(12)
        .zip(pos_in[..n4 * 24].chunks_exact(24))
    {
        let mut vals = [0.0f32; 12];
        for k in 0..12 {
            vals[k] = i16::from_le_bytes([raw24[k * 2], raw24[k * 2 + 1]]) as f32;
        }
        for k in 0..12 {
            dst12[k] = vals[k] * scale + offsets[k];
        }
    }
    for (pt_out, raw6) in out_xyz[n4 * 12..n_pts * 3]
        .chunks_exact_mut(3)
        .zip(pos_in[n4 * 24..n_pts * 6].chunks_exact(6))
    {
        let qx = i16::from_le_bytes([raw6[0], raw6[1]]) as f32;
        let qy = i16::from_le_bytes([raw6[2], raw6[3]]) as f32;
        let qz = i16::from_le_bytes([raw6[4], raw6[5]]) as f32;
        pt_out[0] = qx * scale + ox;
        pt_out[1] = qy * scale + oy;
        pt_out[2] = qz * scale + oz;
    }
    if let Some(rgb_dst) = out_rgb {
        let col_offset = layout.payload_offset + layout.pos_bytes;
        rgb_dst.copy_from_slice(&buf[col_offset..col_offset + layout.color_bytes]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_i16_matches_ties_even() {
        let cases = [
            -32768.5000001,
            -32768.5,
            -32767.5,
            -2.5,
            -1.5,
            -0.5,
            -0.0,
            0.0,
            0.5,
            1.5,
            2.5,
            32766.5,
            f64::from_bits(32767.5f64.to_bits() - 1),
            32767.5,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for v in cases {
            let ref_r = v.round_ties_even();
            let expected = if (-32768.0..=32767.0).contains(&ref_r) {
                Some(ref_r as i16)
            } else {
                None
            };
            assert_eq!(round_i16_ties_even(v), expected, "v={v}");
        }
    }
}
