//! LingTu map I/O, chunk, no-go, edit, and 2D grid primitives (`lingtu_map_io`).

pub mod block_grid;
pub mod common;
pub mod edit;
pub mod grids;
pub mod no_go;
pub mod pcd;
pub mod spatial_chunks;
pub mod terrain_semantics;

#[cfg(test)]
mod bench_lane2 {
    use std::hint::black_box;
    use std::time::Instant;

    use crate::block_grid::{LtMapBlockGridConfig, PersistentBlockGrid};
    use crate::common::LtMapPointXyz;
    use crate::edit::{
        apply_source_edits, LtMapEditOperation, LT_MAP_EDIT_CLUSTERS, LT_MAP_EDIT_RADIUS,
    };
    use crate::grids::distance_transform_2d;
    use crate::pcd::lzf_decompress;
    use crate::spatial_chunks::build_spatial_chunk_plan;

    // Minimal valid LZF encoder for repeatable decompression benchmarks.
    fn lzf_compress_pattern(raw: &[u8]) -> Vec<u8> {
        let mut out = Vec::with_capacity(raw.len());
        let mut i = 0usize;
        while i < raw.len() {
            if i >= 12 && i + 260 <= raw.len() && raw[i..i + 12] == raw[i - 12..i] {
                let mut run = 12usize;
                while run < 260 && i + run < raw.len() && raw[i + run] == raw[i + run - 12] {
                    run += 1;
                }
                let len = run - 2;
                let back = 12 - 1;
                if len < 7 {
                    out.push(((len << 5) | (back >> 8)) as u8);
                    out.push((back & 0xff) as u8);
                } else {
                    out.push(((7 << 5) | (back >> 8)) as u8);
                    out.push((len - 7) as u8);
                    out.push((back & 0xff) as u8);
                }
                i += run;
            } else {
                let lit_len = (raw.len() - i).min(32);
                out.push((lit_len - 1) as u8);
                out.extend_from_slice(&raw[i..i + lit_len]);
                i += lit_len;
            }
        }
        out
    }

    #[test]
    #[ignore]
    fn bench_lane2_map_io() {
        // 1. PersistentBlockGrid::clear_columns on 400 blocks (~200k live cells).
        let cfg = LtMapBlockGridConfig {
            cell_size_m: 0.2,
            block_size: 16,
            hit_log_odds: 0.85,
            miss_log_odds: 0.4,
            min_log_odds: -2.0,
            max_log_odds: 3.5,
            occupied_threshold: 0.7,
            prune_abs_log_odds_below: 0.05,
            max_runtime_cells: 2_000_000,
            max_runtime_blocks: 4_000,
            max_persisted_cells: 2_000_000,
        };
        let mut grid = PersistentBlockGrid::new(cfg).unwrap();
        for bx in 0..20 {
            for by in 0..20 {
                let x0 = bx as f32 * 3.2;
                let y0 = by as f32 * 3.2;
                for lx in 0..8 {
                    for ly in 0..8 {
                        for lz in 0..8 {
                            grid.insert_hit(
                                x0 + lx as f32 * 0.2 + 0.05,
                                y0 + ly as f32 * 0.2 + 0.05,
                                lz as f32 * 0.2 + 0.05,
                            );
                        }
                    }
                }
            }
        }
        let t_clr = Instant::now();
        let mut total_cleared = 0usize;
        for iter in 0..20 {
            let mut cols_xy = Vec::with_capacity(64);
            let x0 = (iter % 10) as f32 * 3.2;
            let y0 = (iter / 10) as f32 * 3.2;
            for k in 0..32 {
                cols_xy.push(x0 + (k % 8) as f32 * 0.2 + 0.05);
                cols_xy.push(y0 + (k / 8) as f32 * 0.2 + 0.05);
            }
            total_cleared += grid.clear_columns(&cols_xy, 32, 0.0, 2.0).unwrap();
        }
        let clear_us = t_clr.elapsed().as_secs_f64() * 1e6 / 20.0;
        black_box(total_cleared);

        // 2. LZF decompression of 16 MB payload.
        let mut raw = Vec::with_capacity(16 * 1024 * 1024);
        for chunk in 0..(16 * 1024 * 1024 / 240) {
            let pat = (chunk as u32).to_le_bytes();
            for _ in 0..20 {
                raw.extend_from_slice(&pat);
                raw.extend_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
            }
        }
        let comp = lzf_compress_pattern(&raw);
        let t_lzf = Instant::now();
        for _ in 0..10 {
            let dec = lzf_decompress(&comp, raw.len()).expect("lzf");
            black_box(dec.len());
        }
        let lzf_ms = t_lzf.elapsed().as_secs_f64() * 1e3 / 10.0;

        // 3. distance_transform_2d on 1024x1024.
        let (rows, cols) = (1024usize, 1024usize);
        let mut feat = vec![0u8; rows * cols];
        for r in 0..rows {
            feat[r * cols] = 1;
            feat[r * cols + cols - 1] = 1;
        }
        for c in 0..cols {
            feat[c] = 1;
            feat[(rows - 1) * cols + c] = 1;
        }
        for k in 0..200 {
            let r = (k * 37 + 19) % rows;
            let c = (k * 73 + 41) % cols;
            feat[r * cols + c] = 1;
        }
        let t_edt = Instant::now();
        for _ in 0..5 {
            let d = distance_transform_2d(&feat, rows, cols).unwrap();
            black_box(d[rows * cols / 2]);
        }
        let edt_ms = t_edt.elapsed().as_secs_f64() * 1e3 / 5.0;

        // 4. Edit radius (40k pts) and clusters (20k pts).
        let mut pts_40k = Vec::with_capacity(40_000);
        for i in 0..40_000 {
            let x = (i % 200) as f32 * 0.08;
            let y = (i / 200) as f32 * 0.08;
            let z = ((i % 7) as f32) * 0.03;
            pts_40k.push(LtMapPointXyz { x, y, z });
        }
        let op_rad = LtMapEditOperation {
            kind: LT_MAP_EDIT_RADIUS,
            radius: 0.25,
            min_points: 8,
            ..Default::default()
        };
        let t_rad = Instant::now();
        let res_rad = apply_source_edits(&pts_40k, &[op_rad]).unwrap();
        let rad_ms = t_rad.elapsed().as_secs_f64() * 1e3;
        black_box(res_rad.selected.len());

        let pts_20k = &pts_40k[..20_000];
        let op_clu = LtMapEditOperation {
            kind: LT_MAP_EDIT_CLUSTERS,
            radius: 0.20,
            neighbors: 4,
            min_cluster_points: 50,
            ..Default::default()
        };
        let t_clu = Instant::now();
        let res_clu = apply_source_edits(pts_20k, &[op_clu]).unwrap();
        let clu_ms = t_clu.elapsed().as_secs_f64() * 1e3;
        black_box(res_clu.selected.len());

        // 5. build_spatial_chunk_plan on 300k pts across 25 tiles.
        let mut pts_300k = Vec::with_capacity(300_000);
        for i in 0..300_000 {
            pts_300k.push(LtMapPointXyz {
                x: (i % 1000) as f32 * 0.1,
                y: ((i / 1000) % 300) as f32 * 0.33,
                z: ((i % 13) as f32) * 0.15,
            });
        }
        let t_chk = Instant::now();
        for _ in 0..5 {
            let plan = build_spatial_chunk_plan(&pts_300k, 20.0, 120_000, 3_600_000, 123);
            black_box(plan.tiles.len());
        }
        let chk_ms = t_chk.elapsed().as_secs_f64() * 1e3 / 5.0;

        println!(
            "[LANE2_BENCH map_io] clear_cols_400blk={clear_us:.1}us | lzf_16mb={lzf_ms:.2}ms | edt_1024={edt_ms:.2}ms | edit_radius_40k={rad_ms:.2}ms | edit_clusters_20k={clu_ms:.2}ms | chunks_300k={chk_ms:.2}ms"
        );
    }
}
