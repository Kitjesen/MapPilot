//! Portable Gateway PCLD v1/v2 wire codec, stateful voxel scene cache,
//! viewer raster/semantic ops, and sim binary packers/unpacker kernel.
//!
//! Zero external dependencies (`std` only). Pure algorithm submodules enforce
//! `#![forbid(unsafe_code)]`; panic-free `extern "C"` symbols live in `ffi`
//! matching `src/kernels/CONTRACT.md`.

pub const LT_POINTCLOUD_CODEC_ABI_VERSION: u32 = 3;

pub mod codec;
pub mod ffi;
pub mod scene_cache;
pub mod sim_pack;
pub mod viewer_ops;

pub use codec::{
    LtPointCloudHeader, PCLD_FLAG_HAS_COLOR, PCLD_MAGIC, PCLD_MAX_STREAM_CODE,
    PCLD_V1_HEADER_SIZE, PCLD_V2_HEADER_BASE_SIZE, PCLD_VERSION_V1, PCLD_VERSION_V2,
};
pub use ffi::*;
pub use scene_cache::{
    pack_voxel_key_f32, pack_voxel_key_f64, quantize_axis_f32, quantize_axis_f64,
    voxel_downsample_f32, voxel_downsample_f64, LtCloudSceneCache, LtSceneCacheConfig,
    LT_SCENE_INGEST_MERGE, LT_SCENE_INGEST_MERGE_REPLACE_XY, LT_SCENE_INGEST_PROMOTE_HITS,
    LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY, LT_SCENE_INGEST_RECORD_HITS,
    LT_SCENE_INGEST_REPLACE, LT_SCENE_INGEST_UPDATE_CLEAN, VOXEL_KEY_BIAS,
};
pub use sim_pack::{
    pack_livox_custom_points, pack_pointcloud2_xyzitr, unpack_pointcloud2_xyz_strided,
    LT_LIVOX_CUSTOM_POINT_BYTES, LT_POINTCLOUD2_XYZITR_STEP,
};
pub use viewer_ops::{
    downsample_min_observed_z_f32, downsample_occupancy_grid, fallback_label_color,
    grid_downsample_factor, map_semantic_colors_i32, LtMinZDownsampleStats,
    LtOccupancyGridSummary,
};

#[cfg(test)]
mod w6_bench {
    use super::*;
    use std::hint::black_box;
    use std::time::Instant;

    fn median_us<F: FnMut()>(warmup: usize, samples: usize, inner_iters: usize, mut f: F) -> f64 {
        for _ in 0..warmup {
            f();
        }
        let mut times = Vec::with_capacity(samples);
        for _ in 0..samples {
            let t0 = Instant::now();
            for _ in 0..inner_iters {
                f();
            }
            times.push(t0.elapsed().as_secs_f64() * 1e6 / (inner_iters as f64));
        }
        times.sort_by(|a, b| a.total_cmp(b));
        times[samples / 2]
    }

    #[test]
    #[ignore]
    fn bench_w6_pointcloud_codec() {
        const N_SCENE: usize = 100_000;
        const N_SCAN: usize = 20_000;

        let mut rng = 0x1234_5678_9ABC_DEF0u64;
        let mut next_f32 = || -> f32 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 40) as f32) / ((1u32 << 24) as f32)
        };

        let mut xyz_100k = Vec::with_capacity(N_SCENE * 3);
        let mut pts_f32_100k = Vec::with_capacity(N_SCENE);
        let mut pts_f64_100k = Vec::with_capacity(N_SCENE);
        let mut rgb_100k = Vec::with_capacity(N_SCENE * 3);
        let mut labels_100k = Vec::with_capacity(N_SCENE);
        for i in 0..N_SCENE {
            let x = next_f32() * 40.0 - 20.0;
            let y = next_f32() * 40.0 - 20.0;
            let z = next_f32() * 4.0 - 0.5;
            xyz_100k.push(x);
            xyz_100k.push(y);
            xyz_100k.push(z);
            pts_f32_100k.push([x, y, z]);
            pts_f64_100k.push([x as f64, y as f64, z as f64]);
            rgb_100k.push((i & 255) as u8);
            rgb_100k.push(((i >> 3) & 255) as u8);
            rgb_100k.push(((i >> 6) & 255) as u8);
            labels_100k.push((i % 200) as i32);
        }

        let mut scan_20k = Vec::with_capacity(N_SCAN);
        let mut xyzi_20k = Vec::with_capacity(N_SCAN * 4);
        let mut rel_t_20k = Vec::with_capacity(N_SCAN);
        let mut rings_20k = Vec::with_capacity(N_SCAN);
        for i in 0..N_SCAN {
            let x = next_f32() * 12.0 - 6.0;
            let y = next_f32() * 12.0 - 6.0;
            let z = next_f32() * 2.5 - 0.3;
            scan_20k.push([x, y, z]);
            xyzi_20k.extend_from_slice(&[x, y, z, (i % 255) as f32 + 0.5]);
            rel_t_20k.push((i as f64) * 5.0e-6);
            rings_20k.push((i % 4) as u16);
        }

        // 1. PCLD v2 100k encode (bounds + quantize + pack)
        let fid = b"map";
        let init_plan = codec::plan_v2_encode(&xyz_100k, N_SCENE as u32, 0.005, true, fid.len() as u8, 123.45, 1).unwrap();
        let mut wire = vec![0u8; init_plan.total_len];
        let enc_us = median_us(2, 7, 5, || {
            let plan = codec::plan_v2_encode(
                black_box(&xyz_100k),
                N_SCENE as u32,
                0.005,
                true,
                fid.len() as u8,
                123.45,
                1,
            )
            .unwrap();
            codec::encode_v2_into(&mut wire, &xyz_100k, N_SCENE as u32, Some(&rgb_100k), fid, 1, 1, 123.45, 1, &plan).unwrap();
            black_box(wire[plan.total_len - 1]);
        });

        // 2. PCLD v2 100k decode
        let mut dec_xyz = vec![0.0f32; N_SCENE * 3];
        let mut dec_rgb = vec![0u8; N_SCENE * 3];
        let dec_us = median_us(2, 7, 10, || {
            let layout = codec::parse_and_validate_frame(black_box(&wire)).unwrap();
            codec::decode_payload(&wire, &layout, &mut dec_xyz, Some(&mut dec_rgb));
            black_box(dec_xyz[0]);
        });

        // 3. LtCloudSceneCache 100k scene + 20k incoming merge_replace_xy
        let mut cache = LtCloudSceneCache::new(0.10, 100_000, 1, 3, 2000);
        cache.replace_points(&pts_f32_100k);
        let merge_us = median_us(2, 7, 5, || {
            cache.merge_points(black_box(&scan_20k), true);
            black_box(cache.point_count());
        });

        // 4. voxel_downsample_f64 on 100k points
        let vds64_us = median_us(2, 7, 5, || {
            let idx = voxel_downsample_f64(black_box(&pts_f64_100k), 0.10);
            black_box(idx.len());
        });

        // 5. map_semantic_colors_i32 on 100k labels (empty + negative palette)
        let mut out_rgb = vec![0u8; N_SCENE * 3];
        let sem_fb_us = median_us(2, 7, 10, || {
            map_semantic_colors_i32(black_box(&labels_100k), &[], &[], &mut out_rgb).unwrap();
            black_box(out_rgb[0]);
        });
        let pal_labels = [-1, 0, 1, 2, 5, 12, 42, 100];
        let pal_rgb = [0x11u8; 24];
        let sem_neg_us = median_us(2, 7, 10, || {
            map_semantic_colors_i32(black_box(&labels_100k), &pal_labels, &pal_rgb, &mut out_rgb).unwrap();
            black_box(out_rgb[0]);
        });

        // 6. pack_livox_custom_points on 20k points
        let mut livox_out = vec![0u8; N_SCAN * LT_LIVOX_CUSTOM_POINT_BYTES];
        let livox_us = median_us(2, 7, 20, || {
            pack_livox_custom_points(black_box(&xyzi_20k), &rel_t_20k, Some(&rings_20k), N_SCAN, &mut livox_out).unwrap();
            black_box(livox_out[0]);
        });

        println!(
            "[W6_BENCH pointcloud_codec] pcld_v2_encode_100k={enc_us:.1}us | pcld_v2_decode_100k={dec_us:.1}us | scene_merge_xy_100k={merge_us:.1}us | vds_f64_100k={vds64_us:.1}us | sem_colors_fb_100k={sem_fb_us:.1}us | sem_colors_neg_100k={sem_neg_us:.1}us | livox_pack_20k={livox_us:.1}us"
        );
    }
}
