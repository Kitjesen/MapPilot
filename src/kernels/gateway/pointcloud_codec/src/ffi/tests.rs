use super::*;
use crate::scene_cache::{
    LT_SCENE_INGEST_MERGE_REPLACE_XY, LT_SCENE_INGEST_PROMOTE_HITS, LT_SCENE_INGEST_REPLACE,
};

#[test]
fn header_struct_size_and_abi_probes() {
    assert_eq!(lt_pointcloud_codec_abi_version(), 3);
    assert_eq!(lt_pointcloud_codec_sizeof_header(), 296);
    assert_eq!(lt_scene_cache_sizeof_config(), 24);
    assert_eq!(lt_viewer_ops_sizeof_min_z_stats(), 24);
    assert_eq!(lt_viewer_ops_sizeof_occupancy_summary(), 24);
    assert_eq!(lt_sim_pack_pointcloud2_step(), 24);
    assert_eq!(lt_sim_pack_livox_point_bytes(), 19);
}

#[test]
fn encode_decode_v1_roundtrip_and_colors() {
    let pts: [f32; 9] = [-10.0, 0.5, 1.25, 0.0, -2.0, 3.0, 10.0, 4.0, -1.5];
    let rgb: [u8; 9] = [10, 20, 30, 40, 50, 60, 70, 80, 90];
    let mut out: *mut u8 = core::ptr::null_mut();
    let mut out_len: usize = 0;

    let rc = unsafe {
        lingtu_encode_pointcloud_v1_f64(
            pts.as_ptr(),
            3,
            0.005,
            rgb.as_ptr(),
            1,
            &mut out,
            &mut out_len,
        )
    };
    assert_eq!(rc, 0);
    assert!(!out.is_null());
    assert_eq!(out_len, 28 + 3 * 6 + 3 * 3);

    let mut hdr = LtPointCloudHeader::default();
    let mut dec_xyz = [0.0f32; 9];
    let mut dec_rgb = [0u8; 9];
    let drc = unsafe {
        lingtu_decode_pointcloud(
            out,
            out_len,
            &mut hdr,
            dec_xyz.as_mut_ptr(),
            3,
            dec_rgb.as_mut_ptr(),
            3,
        )
    };
    assert_eq!(drc, 0);
    assert_eq!(hdr.version, 1);
    assert_eq!(hdr.flags, PCLD_FLAG_HAS_COLOR);
    assert_eq!(hdr.count, 3);
    assert_eq!(dec_rgb, rgb);
    for (a, b) in pts.iter().zip(dec_xyz.iter()) {
        assert!((a - b).abs() <= 0.005);
    }
    unsafe { lingtu_free_buffer(out) };
}

#[test]
fn encode_decode_v2_metadata_and_utf8_frame_id() {
    let pts: [f32; 6] = [-500.0, 10.0, -2.0, 500.0, -10.0, 4.0];
    let fid = "地图/map".as_bytes();
    let mut out: *mut u8 = core::ptr::null_mut();
    let mut out_len: usize = 0;

    let rc = unsafe {
        lingtu_encode_pointcloud_v2(
            pts.as_ptr(),
            2,
            0.005,
            core::ptr::null(),
            0,
            fid.as_ptr() as *const c_char,
            fid.len() as u8,
            7,
            42,
            123.456,
            2,
            &mut out,
            &mut out_len,
        )
    };
    assert_eq!(rc, 0);

    let mut hdr = LtPointCloudHeader::default();
    let prc = unsafe {
        lingtu_decode_pointcloud(
            out,
            out_len,
            &mut hdr,
            core::ptr::null_mut(),
            0,
            core::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(prc, 0);
    assert_eq!(hdr.version, 2);
    assert_eq!(hdr.count, 2);
    assert_eq!(hdr.epoch, 7);
    assert_eq!(hdr.sequence, 42);
    assert_eq!(hdr.stream_code, 2);
    assert!((hdr.stamp_s - 123.456).abs() < 1e-12);
    assert_eq!(&hdr.frame_id[..hdr.frame_id_len as usize], fid);

    let mut dec_xyz = [0.0f32; 6];
    let drc = unsafe {
        lingtu_decode_pointcloud(
            out,
            out_len,
            &mut hdr,
            dec_xyz.as_mut_ptr(),
            2,
            core::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(drc, 0);
    for (a, b) in pts.iter().zip(dec_xyz.iter()) {
        assert!((a - b).abs() < 0.02);
    }
    unsafe { lingtu_free_buffer(out) };
}

#[test]
fn rejects_nonfinite_and_null_and_malformed_frames() {
    let mut out: *mut u8 = core::ptr::null_mut();
    let mut out_len: usize = 0;
    let bad = [1.0f32, f32::NAN, 0.0];

    assert_eq!(
        unsafe {
            lingtu_encode_pointcloud_v1(
                bad.as_ptr(),
                1,
                0.005,
                core::ptr::null(),
                0,
                &mut out,
                &mut out_len,
            )
        },
        -5
    );
    assert_eq!(
        unsafe {
            lingtu_encode_pointcloud_v2(
                bad.as_ptr(),
                1,
                0.005,
                core::ptr::null(),
                0,
                core::ptr::null(),
                0,
                1,
                1,
                0.0,
                0,
                &mut out,
                &mut out_len,
            )
        },
        -5
    );
    assert_eq!(
        unsafe {
            lingtu_encode_pointcloud_v1(
                core::ptr::null(),
                5,
                0.005,
                core::ptr::null(),
                0,
                &mut out,
                &mut out_len,
            )
        },
        -2
    );

    let bad_magic = [b'X'; 28];
    let mut hdr = LtPointCloudHeader::default();
    assert_eq!(
        unsafe {
            lingtu_decode_pointcloud(
                bad_magic.as_ptr(),
                bad_magic.len(),
                &mut hdr,
                core::ptr::null_mut(),
                0,
                core::ptr::null_mut(),
                0,
            )
        },
        -3
    );
    unsafe { lingtu_free_buffer(core::ptr::null_mut()) };
}

#[test]
fn scene_cache_merge_stale_eviction_and_capped_drops() {
    let cache = lt_scene_cache_create(0.2, 120_000, 3, 2, 2);
    assert!(!cache.is_null());

    let base: [[f32; 3]; 5] = [
        [-1.0, -1.0, 0.0],
        [-1.0, -1.0, 1.0],
        [-1.0, -1.0, 2.0],
        [-1.0, -1.0, 3.0],
        [5.0, 5.0, 0.0],
    ];
    let mut count = 0u32;
    assert_eq!(
        unsafe {
            lt_scene_cache_ingest(
                cache,
                base.as_ptr() as *const f32,
                5,
                LT_SCENE_INGEST_REPLACE,
                &mut count,
            )
        },
        0
    );
    assert_eq!(count, 5);

    let fresh: [[f32; 3]; 2] = [[-1.05, -1.05, 0.05], [2.0, 2.0, 0.0]];
    assert_eq!(
        unsafe {
            lt_scene_cache_ingest(
                cache,
                fresh.as_ptr() as *const f32,
                2,
                LT_SCENE_INGEST_MERGE_REPLACE_XY,
                &mut count,
            )
        },
        0
    );
    assert_eq!(count, 6);

    assert_eq!(
        unsafe {
            lt_scene_cache_ingest(
                cache,
                fresh.as_ptr() as *const f32,
                2,
                LT_SCENE_INGEST_MERGE_REPLACE_XY,
                &mut count,
            )
        },
        0
    );
    assert_eq!(count, 4);

    let mut snap = [[0.0f32; 3]; 4];
    let mut snap_n = 0u32;
    assert_eq!(
        unsafe {
            lt_scene_cache_points(cache, snap.as_mut_ptr() as *mut f32, 4, &mut snap_n)
        },
        0
    );
    assert_eq!(snap_n, 4);
    assert_eq!(snap[0], fresh[0]);
    assert_eq!(snap[1], base[3]);
    assert_eq!(snap[2], base[4]);
    assert_eq!(snap[3], fresh[1]);
    unsafe { lt_scene_cache_destroy(cache) };
}

#[test]
fn scene_cache_hit_promotion_and_voxel_helpers() {
    let cache = lt_scene_cache_create(0.1, 3, 2, 3, 16);
    assert!(!cache.is_null());

    let frame1: [[f32; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [3.0, 0.0, 0.0],
    ];
    let mut count = 0u32;
    assert_eq!(
        unsafe {
            lt_scene_cache_ingest(
                cache,
                frame1.as_ptr() as *const f32,
                4,
                LT_SCENE_INGEST_PROMOTE_HITS,
                &mut count,
            )
        },
        0
    );
    assert_eq!(count, 0);
    assert_eq!(
        unsafe {
            lt_scene_cache_ingest(
                cache,
                frame1.as_ptr() as *const f32,
                4,
                LT_SCENE_INGEST_PROMOTE_HITS,
                &mut count,
            )
        },
        0
    );
    assert!(count <= 3 && count > 0);
    unsafe { lt_scene_cache_destroy(cache) };

    let pts: [[f32; 3]; 4] = [
        [0.01, 0.01, 0.01],
        [0.02, 0.02, 0.02],
        [1.0, -2.0, 0.5],
        [1.01, -2.01, 0.51],
    ];
    let mut ds_pts = [[0.0f32; 3]; 4];
    let mut ds_idx = [0i64; 4];
    let mut ds_cnt = 0u32;
    assert_eq!(
        unsafe {
            lt_voxel_downsample_f32(
                pts.as_ptr() as *const f32,
                4,
                0.15,
                ds_pts.as_mut_ptr() as *mut f32,
                ds_idx.as_mut_ptr(),
                4,
                &mut ds_cnt,
            )
        },
        0
    );
    assert_eq!(ds_cnt, 2);
    assert_eq!(&ds_idx[..2], &[0, 2]);
}

#[test]
fn v3_viewer_and_sim_pack_c_abi_roundtrips_and_probes() {
    let mut z_stats = LtMinZDownsampleStats::default();
    assert_eq!(
        unsafe {
            lt_downsample_min_observed_z_f32(
                core::ptr::null(),
                5,
                5,
                2,
                core::ptr::null_mut(),
                0,
                &mut z_stats,
            )
        },
        0
    );
    assert_eq!((z_stats.out_rows, z_stats.out_cols), (3, 3));

    let mut occ_summary = LtOccupancyGridSummary::default();
    assert_eq!(
        unsafe {
            lt_occupancy_grid_downsample_i8(
                core::ptr::null(),
                513,
                513,
                131_072,
                core::ptr::null_mut(),
                0,
                &mut occ_summary,
            )
        },
        0
    );
    assert_eq!(
        (occ_summary.factor, occ_summary.out_rows, occ_summary.out_cols),
        (2, 257, 257)
    );

    let occ_i8 = [-1i8, 0, 100, 0];
    let mut occ_out = [0i8; 4];
    assert_eq!(
        unsafe {
            lt_occupancy_grid_downsample_i8(
                occ_i8.as_ptr(),
                2,
                2,
                16,
                occ_out.as_mut_ptr(),
                4,
                &mut occ_summary,
            )
        },
        0
    );
    assert_eq!(occ_out, occ_i8);
    assert_eq!(
        (
            occ_summary.unknown_count,
            occ_summary.free_count,
            occ_summary.occupied_count
        ),
        (1, 2, 1)
    );

    let xyzi = [1.0f32, 2.0, 3.0, 50.0, 4.0, 5.0, 6.0, 120.0];
    let mut pc2 = [0u8; 48];
    assert_eq!(
        unsafe {
            lt_pack_pointcloud2_xyzitr(
                xyzi.as_ptr(),
                core::ptr::null(),
                core::ptr::null(),
                2,
                pc2.as_mut_ptr(),
                pc2.len(),
            )
        },
        0
    );
    let mut unpacked = [0.0f32; 6];
    let mut kept = 0u32;
    assert_eq!(
        unsafe {
            lt_unpack_pointcloud2_xyz_strided(
                pc2.as_ptr(),
                pc2.len(),
                2,
                24,
                0,
                4,
                8,
                1,
                unpacked.as_mut_ptr(),
                2,
                &mut kept,
            )
        },
        0
    );
    assert_eq!(kept, 2);
    assert_eq!(unpacked, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
}

#[test]
fn null_safety_across_v3_c_abi() {
    assert!(lt_scene_cache_create(f64::NAN, 100, 1, 1, 1).is_null());
    assert!(lt_scene_cache_create(0.1, 0, 1, 1, 1).is_null());
    unsafe {
        lt_scene_cache_destroy(core::ptr::null_mut());
        assert_eq!(lt_scene_cache_clear(core::ptr::null_mut()), -1);
        assert_eq!(
            lt_downsample_min_observed_z_f32(
                core::ptr::null(),
                4,
                4,
                2,
                core::ptr::null_mut(),
                4,
                core::ptr::null_mut(),
            ),
            -2
        );
        assert_eq!(
            lt_occupancy_grid_downsample_f32(
                core::ptr::null(),
                4,
                4,
                16,
                core::ptr::null_mut(),
                16,
                core::ptr::null_mut(),
            ),
            -2
        );
        assert_eq!(
            lt_semantic_colors_rgb_i32(
                core::ptr::null(),
                4,
                core::ptr::null(),
                core::ptr::null(),
                0,
                core::ptr::null_mut(),
                4,
            ),
            -2
        );
        assert_eq!(
            lt_pack_pointcloud2_xyzitr(
                core::ptr::null(),
                core::ptr::null(),
                core::ptr::null(),
                4,
                core::ptr::null_mut(),
                96,
            ),
            -2
        );
        assert_eq!(
            lt_pack_livox_custom_points(
                core::ptr::null(),
                core::ptr::null(),
                core::ptr::null(),
                4,
                core::ptr::null_mut(),
                76,
            ),
            -2
        );
        let mut out_cnt = 0u32;
        assert_eq!(
            lt_unpack_pointcloud2_xyz_strided(
                core::ptr::null(),
                0,
                4,
                24,
                0,
                4,
                8,
                1,
                core::ptr::null_mut(),
                4,
                &mut out_cnt,
            ),
            -2
        );
    }
}
