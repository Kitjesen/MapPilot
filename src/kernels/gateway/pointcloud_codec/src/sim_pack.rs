#![forbid(unsafe_code)]
//! Pure-Rust MuJoCo / Sim PointCloud2 and Livox binary packers and strided XYZ unpacker.

/// Fixed stride for `drivers.sim.mujoco.sensors.make_pointcloud2` (`<fffffH` + 2 zero pad bytes).
pub const LT_POINTCLOUD2_XYZITR_STEP: usize = 24;

/// Fixed record size for Livox `CustomPoint` (`<IfffBBB`: offset_time, x, y, z, refl, tag, line).
pub const LT_LIVOX_CUSTOM_POINT_BYTES: usize = 19;

/// Packs `count` float32 XYZI points plus optional `relative_times` (float32) and `rings` (uint16)
/// into 24-byte little-endian PointCloud2 records matching `struct.pack_into("<fffffH", ...)`.
pub fn pack_pointcloud2_xyzitr(
    xyzi: &[f32],
    relative_times: Option<&[f32]>,
    rings: Option<&[u16]>,
    count: usize,
    out_bytes: &mut [u8],
) -> Result<(), i32> {
    let xyzi_len = count.checked_mul(4).ok_or(-4)?;
    let total_bytes = count.checked_mul(LT_POINTCLOUD2_XYZITR_STEP).ok_or(-4)?;
    if xyzi.len() < xyzi_len {
        return Err(-9);
    }
    if let Some(t) = relative_times {
        if t.len() < count {
            return Err(-9);
        }
    }
    if let Some(r) = rings {
        if r.len() < count {
            return Err(-9);
        }
    }
    if out_bytes.len() < total_bytes {
        return Err(-10);
    }
    if count == 0 {
        return Ok(());
    }

    let out_slice = &mut out_bytes[..total_bytes];
    for (idx, (pt, dst)) in xyzi[..xyzi_len]
        .chunks_exact(4)
        .zip(out_slice.chunks_exact_mut(LT_POINTCLOUD2_XYZITR_STEP))
        .enumerate()
    {
        let rel_t = match relative_times {
            Some(ts) => ts[idx],
            None => 0.0f32,
        };
        let ring = match rings {
            Some(rs) => rs[idx],
            None => 0u16,
        };
        dst[0..4].copy_from_slice(&pt[0].to_le_bytes());
        dst[4..8].copy_from_slice(&pt[1].to_le_bytes());
        dst[8..12].copy_from_slice(&pt[2].to_le_bytes());
        dst[12..16].copy_from_slice(&pt[3].to_le_bytes());
        dst[16..20].copy_from_slice(&rel_t.to_le_bytes());
        dst[20..22].copy_from_slice(&ring.to_le_bytes());
        dst[22] = 0;
        dst[23] = 0;
    }
    Ok(())
}

/// Packs `count` float32 XYZI points, float64 relative times (seconds), and optional uint16 rings
/// into 19-byte little-endian Livox `CustomPoint` records (`<IfffBBB`).
///
/// Returns `-5` on non-finite relative time or intensity, and `-6` on `u32` nanosecond or `u8` line overflow.
pub fn pack_livox_custom_points(
    xyzi: &[f32],
    relative_times_s: &[f64],
    rings: Option<&[u16]>,
    count: usize,
    out_bytes: &mut [u8],
) -> Result<(), i32> {
    let xyzi_len = count.checked_mul(4).ok_or(-4)?;
    let total_bytes = count.checked_mul(LT_LIVOX_CUSTOM_POINT_BYTES).ok_or(-4)?;
    if xyzi.len() < xyzi_len || relative_times_s.len() < count {
        return Err(-9);
    }
    if let Some(r) = rings {
        if r.len() < count {
            return Err(-9);
        }
    }
    if out_bytes.len() < total_bytes {
        return Err(-10);
    }
    if count == 0 {
        return Ok(());
    }

    #[inline(always)]
    fn round_u8_ties_even_f32(v: f32) -> u8 {
        const MAGIC_F32: f32 = 12_582_912.0; // 1.5 * 2^23
        if v <= 0.0 {
            0
        } else if v >= 255.0 {
            255
        } else {
            (v + MAGIC_F32).to_bits() as u8
        }
    }

    const MAX_NS_F64: f64 = u32::MAX as f64;
    let out_slice = &mut out_bytes[..total_bytes];
    let xyzi_slice = &xyzi[..xyzi_len];
    let times_slice = &relative_times_s[..count];

    match rings {
        Some(rs) => {
            for ((pt, &t_s), (&r, dst)) in xyzi_slice
                .chunks_exact(4)
                .zip(times_slice.iter())
                .zip(rs[..count].iter().zip(out_slice.chunks_exact_mut(LT_LIVOX_CUSTOM_POINT_BYTES)))
            {
                let offset_time = if t_s >= 0.0 && t_s <= 4.294_967_295 {
                    (t_s * 1_000_000_000.0) as u32
                } else if !t_s.is_finite() {
                    return Err(-5);
                } else if t_s <= 0.0 {
                    0u32
                } else {
                    let ns = t_s * 1_000_000_000.0;
                    if !ns.is_finite() || ns > MAX_NS_F64 {
                        return Err(-6);
                    }
                    ns as u32
                };

                let inten = pt[3];
                if !inten.is_finite() {
                    return Err(-5);
                }
                if r > 255 {
                    return Err(-6);
                }
                let reflectivity = round_u8_ties_even_f32(inten);

                let w0 = (offset_time as u64) | ((pt[0].to_bits() as u64) << 32);
                let w1 = (pt[1].to_bits() as u64) | ((pt[2].to_bits() as u64) << 32);
                dst[0..8].copy_from_slice(&w0.to_le_bytes());
                dst[8..16].copy_from_slice(&w1.to_le_bytes());
                dst[16] = reflectivity;
                dst[17] = 0x00;
                dst[18] = r as u8;
            }
        }
        None => {
            for ((pt, &t_s), dst) in xyzi_slice
                .chunks_exact(4)
                .zip(times_slice.iter())
                .zip(out_slice.chunks_exact_mut(LT_LIVOX_CUSTOM_POINT_BYTES))
            {
                let offset_time = if t_s >= 0.0 && t_s <= 4.294_967_295 {
                    (t_s * 1_000_000_000.0) as u32
                } else if !t_s.is_finite() {
                    return Err(-5);
                } else if t_s <= 0.0 {
                    0u32
                } else {
                    let ns = t_s * 1_000_000_000.0;
                    if !ns.is_finite() || ns > MAX_NS_F64 {
                        return Err(-6);
                    }
                    ns as u32
                };

                let inten = pt[3];
                if !inten.is_finite() {
                    return Err(-5);
                }
                let reflectivity = round_u8_ties_even_f32(inten);

                let w0 = (offset_time as u64) | ((pt[0].to_bits() as u64) << 32);
                let w1 = (pt[1].to_bits() as u64) | ((pt[2].to_bits() as u64) << 32);
                dst[0..8].copy_from_slice(&w0.to_le_bytes());
                dst[8..16].copy_from_slice(&w1.to_le_bytes());
                dst[16] = reflectivity;
                dst[17] = 0x00;
                dst[18] = 0u8;
            }
        }
    }
    Ok(())
}

/// Unpacks `count` little-endian float32 XYZ triplets from a strided PointCloud2 byte buffer.
///
/// When `filter_finite` is true, rows with any NaN or infinite coordinate are omitted in-place.
/// Returns the number of output points written into `out_xyz`.
#[allow(clippy::too_many_arguments)]
pub fn unpack_pointcloud2_xyz_strided(
    raw: &[u8],
    count: usize,
    point_step: usize,
    offset_x: usize,
    offset_y: usize,
    offset_z: usize,
    filter_finite: bool,
    out_xyz: &mut [f32],
) -> Result<usize, i32> {
    if point_step == 0 {
        return Err(-3);
    }
    if count == 0 {
        return Ok(0);
    }
    let out_floats = count.checked_mul(3).ok_or(-4)?;
    if out_xyz.len() < out_floats {
        return Err(-10);
    }

    let max_off = offset_x.max(offset_y).max(offset_z);
    let end_off = max_off.checked_add(4).ok_or(-4)?;
    let last_base = (count - 1).checked_mul(point_step).ok_or(-4)?;
    let required_bytes = last_base.checked_add(end_off).ok_or(-4)?;
    if required_bytes > raw.len() {
        return Err(-9);
    }

    let mut written = 0usize;
    let contiguous_xyz = offset_x.checked_add(4) == Some(offset_y)
        && offset_y.checked_add(4) == Some(offset_z);

    if contiguous_xyz {
        let mut base = offset_x;
        for _ in 0..count {
            let chunk = &raw[base..base + 12];
            let x = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            let y = f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            let z = f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
            base += point_step;
            if !filter_finite || (x.is_finite() && y.is_finite() && z.is_finite()) {
                out_xyz[written] = x;
                out_xyz[written + 1] = y;
                out_xyz[written + 2] = z;
                written += 3;
            }
        }
    } else {
        let mut base = 0usize;
        for _ in 0..count {
            let bx = base + offset_x;
            let by = base + offset_y;
            let bz = base + offset_z;
            let x = f32::from_le_bytes([raw[bx], raw[bx + 1], raw[bx + 2], raw[bx + 3]]);
            let y = f32::from_le_bytes([raw[by], raw[by + 1], raw[by + 2], raw[by + 3]]);
            let z = f32::from_le_bytes([raw[bz], raw[bz + 1], raw[bz + 2], raw[bz + 3]]);
            base += point_step;
            if !filter_finite || (x.is_finite() && y.is_finite() && z.is_finite()) {
                out_xyz[written] = x;
                out_xyz[written + 1] = y;
                out_xyz[written + 2] = z;
                written += 3;
            }
        }
    }

    Ok(written / 3)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_and_unpack_pointcloud2_roundtrip() {
        let xyzi = [1.0f32, 2.0, 3.0, 42.5, -4.0, f32::NAN, 6.0, 0.0, 7.0, 8.0, 9.0, 255.0];
        let times = [0.0f32, 0.01, 0.05];
        let rings = [0u16, 2, 3];
        let mut buf = vec![0xAAu8; 3 * LT_POINTCLOUD2_XYZITR_STEP];
        pack_pointcloud2_xyzitr(&xyzi, Some(&times), Some(&rings), 3, &mut buf).unwrap();
        // Verify trailing 2 pad bytes are explicitly zeroed.
        assert_eq!(&buf[22..24], &[0, 0]);
        assert_eq!(u16::from_le_bytes([buf[44], buf[45]]), 2);

        let mut out_xyz = [0.0f32; 9];
        let kept =
            unpack_pointcloud2_xyz_strided(&buf, 3, LT_POINTCLOUD2_XYZITR_STEP, 0, 4, 8, true, &mut out_xyz)
                .unwrap();
        assert_eq!(kept, 2);
        assert_eq!(&out_xyz[..6], &[1.0, 2.0, 3.0, 7.0, 8.0, 9.0]);
    }

    #[test]
    fn pack_livox_custom_points_matches_layout_and_ties_even() {
        let xyzi = [1.5f32, -2.5, 3.5, 2.5, 0.0, 0.0, 0.0, 3.5, 1.0, 1.0, 1.0, 999.0];
        let times = [-0.01f64, 0.025, 0.1];
        let rings = [1u16, 3, 2];
        let mut buf = vec![0u8; 3 * LT_LIVOX_CUSTOM_POINT_BYTES];
        pack_livox_custom_points(&xyzi, &times, Some(&rings), 3, &mut buf).unwrap();

        assert_eq!(u32::from_le_bytes(buf[0..4].try_into().unwrap()), 0);
        assert_eq!(f32::from_le_bytes(buf[4..8].try_into().unwrap()), 1.5);
        assert_eq!(buf[16], 2); // 2.5 -> ties to even = 2
        assert_eq!(buf[17], 0);
        assert_eq!(buf[18], 1);

        let p1 = &buf[19..38];
        assert_eq!(u32::from_le_bytes(p1[0..4].try_into().unwrap()), 25_000_000);
        assert_eq!(p1[16], 4); // 3.5 -> ties to even = 4
        assert_eq!(p1[18], 3);

        let p2 = &buf[38..57];
        assert_eq!(p2[16], 255); // clipped to 255
    }

    #[test]
    fn strided_unpack_handles_non_contiguous_offsets_and_short_buffer() {
        let mut raw = vec![0u8; 20];
        raw[12..16].copy_from_slice(&1.25f32.to_le_bytes()); // x @ 12
        raw[0..4].copy_from_slice(&(-2.5f32).to_le_bytes()); // y @ 0
        raw[8..12].copy_from_slice(&3.75f32.to_le_bytes()); // z @ 8

        let mut out = [0.0f32; 3];
        let n = unpack_pointcloud2_xyz_strided(&raw, 1, 20, 12, 0, 8, true, &mut out).unwrap();
        assert_eq!(n, 1);
        assert_eq!(out, [1.25, -2.5, 3.75]);

        assert_eq!(
            unpack_pointcloud2_xyz_strided(&raw[..15], 1, 20, 12, 0, 8, true, &mut out),
            Err(-9)
        );
    }
}
