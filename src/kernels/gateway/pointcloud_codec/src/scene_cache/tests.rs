use super::downsample::*;
use super::hash_tables::*;
use super::*;

// Codex witness: duplicate survivor after max_stale_drops=1 must stay indexed.
#[test]
fn duplicate_survivor_membership() {
    let mut cache = LtCloudSceneCache::new(1.0, 10, 1, 1, 1);
    let a = [0.0f32, 0.0, 0.0];
    let b = [0.0f32, 0.0, 1.0];
    cache.replace_points(&[a, a]);
    assert_eq!(cache.point_count(), 2);
    cache.update_clean_points(&[b]);
    assert_eq!(cache.point_count(), 1);
    cache.merge_points(&[a], false);
    assert_eq!(cache.point_count(), 1);
}

// Codex witness: compact and wide paths must agree on / voxel quantization.
#[test]
fn downsample_div_parity() {
    let base64 = [[0.29f64, 0.0, 0.0], [0.30, 0.0, 0.0]];
    let wide64 = [[0.29f64, 0.0, 0.0], [0.30, 0.0, 0.0], [110_000.0, 0.0, 0.0]];
    assert_eq!(voxel_downsample_f64(&base64, 0.1), vec![0]);
    assert_eq!(voxel_downsample_f64(&wide64, 0.1), vec![0, 2]);

    let base32 = [[1.29f32, 0.0, 0.0], [1.30, 0.0, 0.0]];
    let wide32 = [[1.29f32, 0.0, 0.0], [1.30, 0.0, 0.0], [110_000.0, 0.0, 0.0]];
    assert_eq!(voxel_downsample_f32(&base32, 0.1), vec![0]);
    assert_eq!(voxel_downsample_f32(&wide32, 0.1), vec![0, 2]);
}

// Codex witness: mixed finite/NaN cloud must not panic in compact bitmap path.
#[test]
fn mixed_nan_no_panic() {
    let pts64 = [[1.0f64, 0.0, 0.0], [f64::NAN, 0.0, 0.0]];
    assert_eq!(voxel_downsample_f64(&pts64, 1.0), vec![0, 1]);

    let pts32 = [[1.0f32, 0.0, 0.0], [f32::NAN, 0.0, 0.0]];
    assert_eq!(voxel_downsample_f32(&pts32, 1.0), vec![0, 1]);
}

// Prove localized XY-column index AND parallel speculative `limit_indices_with_pool`
// match sequential reference bit-for-bit across stale drops, duplicates, and max_points caps.
#[test]
fn localized_xy_index_and_spec_limit_match_reference() {
    let mut rng = 0xCAFE_BABE_1122_3344u64;
    let mut next_f = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    let mut scene = Vec::with_capacity(20_000);
    for _ in 0..20_000 {
        scene.push([next_f() * 30.0 - 15.0, next_f() * 30.0 - 15.0, next_f() * 3.0]);
    }
    // Inject explicit duplicate resident points inside the localized update box.
    scene.push([0.05, 0.05, 0.05]);
    scene.push([0.05, 0.05, 0.05]);

    // 1. Speculative parallel `limit_indices_with_pool` vs sequential `limit_indices_into`.
    let mut seq_set = FlatKeySet::new();
    let mut seq_bits = ReusableBitset::new();
    let mut seq_idx = Vec::new();
    limit_indices_into(&scene, 0.10, 12_000, &mut seq_set, &mut seq_bits, &mut seq_idx);

    let mut par_set = FlatKeySet::new();
    let mut par_bits = ReusableBitset::new();
    let mut par_idx = Vec::new();
    let mut pool = None;
    let mut scene_owned = scene.clone();
    limit_indices_owned_with_pool(
        &mut scene_owned,
        0.10,
        12_000,
        &mut par_set,
        &mut par_bits,
        &mut par_idx,
        &mut pool,
    );
    assert_eq!(scene_owned, scene, "zero-copy pool must restore owned Vec intact");
    assert_eq!(par_idx, seq_idx, "parallel speculative limit_indices must be bit-exact");

    // 2. Multi-frame localized XY column updates with stale grace=2 and max_stale_drops=50.
    let mut cache = LtCloudSceneCache::new(0.10, 30_000, 1, 2, 50);
    cache.replace_points(&scene);
    // Reference simulation on identical Vecs.
    let mut ref_pts = cache.points_slice().to_vec();
    let mut ref_keys = cache.keys_slice().to_vec();
    let mut ref_stale = cache.stale_slice().to_vec();
    for frame in 0..5 {
        let mut scan = Vec::with_capacity(600);
        for k in 0..600 {
            scan.push([
                (k % 25) as f32 * 0.10 + 0.05,
                (k / 25) as f32 * 0.10 + 0.05,
                0.50 + frame as f32 * 0.20,
            ]);
        }
        cache.merge_points(&scan, true);

        // Reference exact sequential update_clean + merge.
        let inv = (1.0 / 0.10f64) as f32;
        let mut frame_vox = std::collections::HashMap::<i64, usize>::new();
        let mut frame_xy = std::collections::HashSet::<i64>::new();
        let mut uniq = Vec::new();
        for (i, &p) in scan.iter().enumerate() {
            let k = pack_voxel_key_f32(p, inv);
            if let std::collections::hash_map::Entry::Vacant(v) = frame_vox.entry(k) {
                v.insert(i);
                frame_xy.insert(k >> 21);
                uniq.push((i, k));
            }
        }
        let mut n_pts = Vec::new();
        let mut n_keys = Vec::new();
        let mut n_stale = Vec::new();
        let mut dropped = 0usize;
        for i in 0..ref_pts.len() {
            let k = ref_keys[i];
            if let Some(&src) = frame_vox.get(&k) {
                n_pts.push(scan[src]);
                n_keys.push(k);
                n_stale.push(0);
            } else if frame_xy.contains(&(k >> 21)) {
                let ns = ref_stale[i] + 1;
                if ns >= 2 && dropped < 50 {
                    dropped += 1;
                } else {
                    n_pts.push(ref_pts[i]);
                    n_keys.push(k);
                    n_stale.push(ns);
                }
            } else {
                n_pts.push(ref_pts[i]);
                n_keys.push(k);
                n_stale.push(ref_stale[i]);
            }
        }
        let mut present: std::collections::HashSet<i64> = n_keys.iter().copied().collect();
        for (fi, k) in uniq {
            if present.insert(k) {
                n_pts.push(scan[fi]);
                n_keys.push(k);
                n_stale.push(0);
            }
        }
        ref_pts = n_pts;
        ref_keys = n_keys;
        ref_stale = n_stale;

        assert_eq!(cache.points_slice(), ref_pts.as_slice(), "frame {frame}: points mismatch");
        assert_eq!(cache.keys_slice(), ref_keys.as_slice(), "frame {frame}: keys mismatch");
        assert_eq!(cache.stale_slice(), ref_stale.as_slice(), "frame {frame}: stale mismatch");
    }
}
