//! One-hop 3DGS `.ply` -> 32-byte `.splat` packer (zero-`unsafe`, GIL released).

use std::cmp::Ordering;
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyList, PyTuple};

const SH_C0: f64 = 0.282_094_791_773_878_14;
const SPLAT_RECORD_BYTES: usize = 32;
// Exact right-handed rotation Rx(-pi/2): (x, y, z) -> (x, z, -y).
const Q_LINGTU_TO_GLTF_YUP: [f64; 4] = [
    std::f64::consts::FRAC_1_SQRT_2,
    -std::f64::consts::FRAC_1_SQRT_2,
    0.0,
    0.0,
];

/// Summary returned after packing a `.splat` file.
#[derive(Debug)]
pub struct SplatExportSummary {
    pub input_splats: usize,
    pub exported_splats: usize,
    pub size_bytes: usize,
    pub coordinate_frame: &'static str,
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
}

#[derive(Clone, Copy)]
enum PlyType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PlyType {
    fn from_name(name: &str) -> Result<Self, String> {
        match name {
            "char" | "int8" => Ok(Self::I8),
            "uchar" | "uint8" => Ok(Self::U8),
            "short" | "int16" => Ok(Self::I16),
            "ushort" | "uint16" => Ok(Self::U16),
            "int" | "int32" => Ok(Self::I32),
            "uint" | "uint32" => Ok(Self::U32),
            "float" | "float32" => Ok(Self::F32),
            "double" | "float64" => Ok(Self::F64),
            _ => Err(format!("Unsupported PLY property type {name:?}")),
        }
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }

    #[inline(always)]
    fn read_f64(self, b: &[u8]) -> f64 {
        match self {
            Self::I8 => (b[0] as i8) as f64,
            Self::U8 => b[0] as f64,
            Self::I16 => i16::from_le_bytes([b[0], b[1]]) as f64,
            Self::U16 => u16::from_le_bytes([b[0], b[1]]) as f64,
            Self::I32 => i32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            Self::U32 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            Self::F32 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            Self::F64 => f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]),
        }
    }
}

fn rotation_matrix_to_quat_wxyz(m: [[f64; 3]; 3]) -> [f64; 4] {
    let tr = m[0][0] + m[1][1] + m[2][2];
    let (w, x, y, z) = if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        (
            0.25 * s,
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
        )
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        (
            (m[2][1] - m[1][2]) / s,
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
        )
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        (
            (m[0][2] - m[2][0]) / s,
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
        )
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        (
            (m[1][0] - m[0][1]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
        )
    };
    let n = (w * w + x * x + y * y + z * z).sqrt();
    if n <= 1e-12 {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        [w / n, x / n, y / n, z / n]
    }
}

#[inline(always)]
fn quat_mul_norm(ql: [f64; 4], qr: [f64; 4]) -> [f64; 4] {
    let w = ql[0] * qr[0] - ql[1] * qr[1] - ql[2] * qr[2] - ql[3] * qr[3];
    let x = ql[0] * qr[1] + ql[1] * qr[0] + ql[2] * qr[3] - ql[3] * qr[2];
    let y = ql[0] * qr[2] - ql[1] * qr[3] + ql[2] * qr[0] + ql[3] * qr[1];
    let z = ql[0] * qr[3] + ql[1] * qr[2] - ql[2] * qr[1] + ql[3] * qr[0];
    let n = (w * w + x * x + y * y + z * z).sqrt();
    if n > 1e-12 {
        [w / n, x / n, y / n, z / n]
    } else {
        [w, x, y, z]
    }
}

struct SplatRecord {
    orig_idx: usize,
    importance: f64,
    pos: [f32; 3],
    scale: [f32; 3],
    rgb_raw: [f32; 3],
    alpha: f32,
    rot: [f64; 4],
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

/// Stream a 3DGS `.ply` file into a sorted, 32-byte packed `.splat` file.
pub fn ply_to_splat_core(
    ply_path: &Path,
    output_path: &Path,
    sim3_matrix: Option<[f64; 16]>,
    convert_lingtu_to_gltf_yup: bool,
    min_opacity: f64,
    max_splats: usize,
) -> Result<SplatExportSummary, String> {
    let raw = fs::read(ply_path).map_err(|e| format!("Failed reading PLY {ply_path:?}: {e}"))?;
    let (hdr_end, body_start) = if let Some(idx) = find_subslice(&raw, b"end_header\n") {
        (idx, idx + 11)
    } else if let Some(idx) = find_subslice(&raw, b"end_header\r\n") {
        (idx, idx + 12)
    } else {
        return Err(format!("Invalid PLY file (missing end_header): {ply_path:?}"));
    };

    let header_text = String::from_utf8_lossy(&raw[..hdr_end]);
    let body = &raw[body_start..];

    let mut fmt = String::new();
    let mut vertex_count: usize = 0;
    let mut in_vertex = false;
    let mut props: Vec<(String, PlyType, usize)> = Vec::new();
    let mut stride: usize = 0;

    for raw_line in header_text.lines() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with("comment ") {
            continue;
        }
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts[0] == "format" && parts.len() >= 2 {
            fmt = parts[1].to_string();
        } else if parts[0] == "element" && parts.len() >= 3 {
            in_vertex = parts[1] == "vertex";
            if in_vertex {
                vertex_count = parts[2]
                    .parse::<usize>()
                    .map_err(|_| "Invalid PLY vertex count".to_string())?;
            }
        } else if parts[0] == "property" && in_vertex && parts.len() >= 3 && parts[1] != "list" {
            let pt = PlyType::from_name(parts[1])?;
            props.push((parts[2].to_string(), pt, stride));
            stride += pt.size();
        }
    }

    let coord_frame = if convert_lingtu_to_gltf_yup {
        "gltf_yup"
    } else {
        "lingtu_zup"
    };

    if vertex_count == 0 {
        write_atomic(output_path, &[])?;
        return Ok(SplatExportSummary {
            input_splats: 0,
            exported_splats: 0,
            size_bytes: 0,
            coordinate_frame: coord_frame,
            bounds_min: [0.0; 3],
            bounds_max: [0.0; 3],
        });
    }

    let find_prop = |name: &str| props.iter().position(|(n, _, _)| n == name);
    let ix = find_prop("x").ok_or_else(|| "PLY missing required vertex field 'x'".to_string())?;
    let iy = find_prop("y").ok_or_else(|| "PLY missing required vertex field 'y'".to_string())?;
    let iz = find_prop("z").ok_or_else(|| "PLY missing required vertex field 'z'".to_string())?;
    let iscale = match (find_prop("scale_0"), find_prop("scale_1"), find_prop("scale_2")) {
        (Some(a), Some(b), Some(c)) => Some([a, b, c]),
        _ => None,
    };
    let ifdc = match (find_prop("f_dc_0"), find_prop("f_dc_1"), find_prop("f_dc_2")) {
        (Some(a), Some(b), Some(c)) => Some([a, b, c]),
        _ => None,
    };
    let irgb = if ifdc.is_none() {
        match (find_prop("red"), find_prop("green"), find_prop("blue")) {
            (Some(a), Some(b), Some(c)) => Some([a, b, c]),
            _ => None,
        }
    } else {
        None
    };
    let iop = find_prop("opacity");
    let irot = match (
        find_prop("rot_0"),
        find_prop("rot_1"),
        find_prop("rot_2"),
        find_prop("rot_3"),
    ) {
        (Some(a), Some(b), Some(c), Some(d)) => Some([a, b, c, d]),
        _ => None,
    };

    // Precompute Sim(3) decomposition (scale, R, t, q_rot) once.
    let sim3 = sim3_matrix.map(|m| {
        let lin = [
            [m[0], m[1], m[2]],
            [m[4], m[5], m[6]],
            [m[8], m[9], m[10]],
        ];
        let det = lin[0][0] * (lin[1][1] * lin[2][2] - lin[1][2] * lin[2][1])
            - lin[0][1] * (lin[1][0] * lin[2][2] - lin[1][2] * lin[2][0])
            + lin[0][2] * (lin[1][0] * lin[2][1] - lin[1][1] * lin[2][0]);
        let scale_f = det.abs().max(1e-12).cbrt();
        let inv_s = 1.0 / scale_f.max(1e-12);
        let rot_m = [
            [lin[0][0] * inv_s, lin[0][1] * inv_s, lin[0][2] * inv_s],
            [lin[1][0] * inv_s, lin[1][1] * inv_s, lin[1][2] * inv_s],
            [lin[2][0] * inv_s, lin[2][1] * inv_s, lin[2][2] * inv_s],
        ];
        let q_rot = rotation_matrix_to_quat_wxyz(rot_m);
        let trans = [m[3], m[7], m[11]];
        (scale_f, rot_m, trans, q_rot)
    });

    let mut records: Vec<SplatRecord> = Vec::with_capacity(vertex_count.min(max_splats.max(1024)));
    let mut bounds_min = [f64::INFINITY; 3];
    let mut bounds_max = [f64::NEG_INFINITY; 3];
    let mut max_raw_rgb = 0.0f32;
    let mut input_splats: usize = 0;

    let mut process_vertex = |orig_idx: usize,
                              px: f64,
                              py: f64,
                              pz: f64,
                              scl: [f64; 3],
                              rgb_v: [f32; 3],
                              alpha_f32: f32,
                              rot_in: [f64; 4]| {
        input_splats += 1;
        let alpha = alpha_f32 as f64;
        if !(px.is_finite()
            && py.is_finite()
            && pz.is_finite()
            && scl[0].is_finite()
            && scl[1].is_finite()
            && scl[2].is_finite()
            && rgb_v[0].is_finite()
            && rgb_v[1].is_finite()
            && rgb_v[2].is_finite()
            && alpha.is_finite()
            && rot_in[0].is_finite()
            && rot_in[1].is_finite()
            && rot_in[2].is_finite()
            && rot_in[3].is_finite()
            && alpha >= min_opacity)
        {
            return;
        }
        if irgb.is_some() {
            max_raw_rgb = max_raw_rgb.max(rgb_v[0]).max(rgb_v[1]).max(rgb_v[2]);
        }

        let rn = (rot_in[0] * rot_in[0]
            + rot_in[1] * rot_in[1]
            + rot_in[2] * rot_in[2]
            + rot_in[3] * rot_in[3])
            .sqrt();
        let mut rot = if rn > 1e-12 {
            [rot_in[0] / rn, rot_in[1] / rn, rot_in[2] / rn, rot_in[3] / rn]
        } else {
            rot_in
        };

        let (mut x, mut y, mut z) = (px, py, pz);
        let mut s = scl;
        if let Some((scale_f, rot_m, trans, q_rot)) = sim3 {
            let nx = scale_f * (rot_m[0][0] * x + rot_m[0][1] * y + rot_m[0][2] * z) + trans[0];
            let ny = scale_f * (rot_m[1][0] * x + rot_m[1][1] * y + rot_m[1][2] * z) + trans[1];
            let nz = scale_f * (rot_m[2][0] * x + rot_m[2][1] * y + rot_m[2][2] * z) + trans[2];
            x = nx;
            y = ny;
            z = nz;
            s = [s[0] * scale_f, s[1] * scale_f, s[2] * scale_f];
            rot = quat_mul_norm(q_rot, rot);
        }

        if x < bounds_min[0] { bounds_min[0] = x; }
        if y < bounds_min[1] { bounds_min[1] = y; }
        if z < bounds_min[2] { bounds_min[2] = z; }
        if x > bounds_max[0] { bounds_max[0] = x; }
        if y > bounds_max[1] { bounds_max[1] = y; }
        if z > bounds_max[2] { bounds_max[2] = z; }

        let final_pos = if convert_lingtu_to_gltf_yup {
            rot = quat_mul_norm(Q_LINGTU_TO_GLTF_YUP, rot);
            [x as f32, z as f32, (-y) as f32]
        } else {
            [x as f32, y as f32, z as f32]
        };

        let importance = s[0] * s[1] * s[2] * alpha;
        records.push(SplatRecord {
            orig_idx,
            importance,
            pos: final_pos,
            scale: [
                s[0].clamp(1e-6, 100.0) as f32,
                s[1].clamp(1e-6, 100.0) as f32,
                s[2].clamp(1e-6, 100.0) as f32,
            ],
            rgb_raw: rgb_v,
            alpha: alpha_f32,
            rot,
        });
    };

    if fmt == "binary_little_endian" {
        if stride == 0 || body.len() < vertex_count.saturating_mul(stride) {
            return Err("Truncated binary_little_endian PLY body".to_string());
        }
        let (_, tx, ox) = props[ix];
        let (_, ty, oy) = props[iy];
        let (_, tz, oz) = props[iz];
        let p_scl = iscale.map(|[a, b, c]| [(props[a].1, props[a].2), (props[b].1, props[b].2), (props[c].1, props[c].2)]);
        let p_dc = ifdc.map(|[a, b, c]| [(props[a].1, props[a].2), (props[b].1, props[b].2), (props[c].1, props[c].2)]);
        let p_rgb = irgb.map(|[a, b, c]| [(props[a].1, props[a].2), (props[b].1, props[b].2), (props[c].1, props[c].2)]);
        let p_op = iop.map(|a| (props[a].1, props[a].2));
        let p_rot = irot.map(|[a, b, c, d]| [
            (props[a].1, props[a].2),
            (props[b].1, props[b].2),
            (props[c].1, props[c].2),
            (props[d].1, props[d].2),
        ]);

        for (i, rec) in body[..vertex_count * stride].chunks_exact(stride).enumerate() {
            let px = (tx.read_f64(&rec[ox..]) as f32) as f64;
            let py = (ty.read_f64(&rec[oy..]) as f32) as f64;
            let pz = (tz.read_f64(&rec[oz..]) as f32) as f64;
            let scl = match p_scl {
                Some([(t0, o0), (t1, o1), (t2, o2)]) => [
                    (t0.read_f64(&rec[o0..]).clamp(-12.0, 6.0).exp() as f32) as f64,
                    (t1.read_f64(&rec[o1..]).clamp(-12.0, 6.0).exp() as f32) as f64,
                    (t2.read_f64(&rec[o2..]).clamp(-12.0, 6.0).exp() as f32) as f64,
                ],
                None => [0.02f32 as f64; 3],
            };
            let rgb_v = if let Some([(t0, o0), (t1, o1), (t2, o2)]) = p_dc {
                [
                    (0.5 + SH_C0 * (t0.read_f64(&rec[o0..]) as f32 as f64)).clamp(0.0, 1.0) as f32,
                    (0.5 + SH_C0 * (t1.read_f64(&rec[o1..]) as f32 as f64)).clamp(0.0, 1.0) as f32,
                    (0.5 + SH_C0 * (t2.read_f64(&rec[o2..]) as f32 as f64)).clamp(0.0, 1.0) as f32,
                ]
            } else if let Some([(t0, o0), (t1, o1), (t2, o2)]) = p_rgb {
                [
                    t0.read_f64(&rec[o0..]) as f32,
                    t1.read_f64(&rec[o1..]) as f32,
                    t2.read_f64(&rec[o2..]) as f32,
                ]
            } else {
                [0.75f32; 3]
            };
            let alpha_f32 = match p_op {
                Some((t, o)) => {
                    let op = t.read_f64(&rec[o..]).clamp(-20.0, 20.0);
                    (1.0 / (1.0 + (-op).exp())) as f32
                }
                None => 1.0f32,
            };
            let rot_in = match p_rot {
                Some([(t0, o0), (t1, o1), (t2, o2), (t3, o3)]) => {
                    let q = [
                        t0.read_f64(&rec[o0..]),
                        t1.read_f64(&rec[o1..]),
                        t2.read_f64(&rec[o2..]),
                        t3.read_f64(&rec[o3..]),
                    ];
                    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
                    if n > 1e-12 {
                        [
                            (q[0] / n) as f32 as f64,
                            (q[1] / n) as f32 as f64,
                            (q[2] / n) as f32 as f64,
                            (q[3] / n) as f32 as f64,
                        ]
                    } else {
                        [1.0, 0.0, 0.0, 0.0]
                    }
                }
                None => [1.0, 0.0, 0.0, 0.0],
            };
            process_vertex(i, px, py, pz, scl, rgb_v, alpha_f32, rot_in);
        }
    } else if fmt == "ascii" {
        let text = String::from_utf8_lossy(body);
        let n_props = props.len();
        for (i, line) in text.lines().take(vertex_count).enumerate() {
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            let vals: Vec<f64> = trimmed
                .split_whitespace()
                .map(|t| t.parse::<f64>().unwrap_or(f64::NAN))
                .collect();
            if vals.len() < n_props {
                continue;
            }
            let px = (vals[ix] as f32) as f64;
            let py = (vals[iy] as f32) as f64;
            let pz = (vals[iz] as f32) as f64;
            let scl = match iscale {
                Some([a, b, c]) => [
                    (vals[a].clamp(-12.0, 6.0).exp() as f32) as f64,
                    (vals[b].clamp(-12.0, 6.0).exp() as f32) as f64,
                    (vals[c].clamp(-12.0, 6.0).exp() as f32) as f64,
                ],
                None => [0.02f32 as f64; 3],
            };
            let rgb_v = if let Some([a, b, c]) = ifdc {
                [
                    (0.5 + SH_C0 * (vals[a] as f32 as f64)).clamp(0.0, 1.0) as f32,
                    (0.5 + SH_C0 * (vals[b] as f32 as f64)).clamp(0.0, 1.0) as f32,
                    (0.5 + SH_C0 * (vals[c] as f32 as f64)).clamp(0.0, 1.0) as f32,
                ]
            } else if let Some([a, b, c]) = irgb {
                [vals[a] as f32, vals[b] as f32, vals[c] as f32]
            } else {
                [0.75f32; 3]
            };
            let alpha_f32 = match iop {
                Some(a) => (1.0 / (1.0 + (-(vals[a].clamp(-20.0, 20.0))).exp())) as f32,
                None => 1.0f32,
            };
            let rot_in = match irot {
                Some([a, b, c, d]) => {
                    let q = [vals[a], vals[b], vals[c], vals[d]];
                    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
                    if n > 1e-12 {
                        [
                            (q[0] / n) as f32 as f64,
                            (q[1] / n) as f32 as f64,
                            (q[2] / n) as f32 as f64,
                            (q[3] / n) as f32 as f64,
                        ]
                    } else {
                        [1.0, 0.0, 0.0, 0.0]
                    }
                }
                None => [1.0, 0.0, 0.0, 0.0],
            };
            process_vertex(i, px, py, pz, scl, rgb_v, alpha_f32, rot_in);
        }
    } else {
        return Err(format!("Unsupported PLY format {fmt:?}: {ply_path:?}"));
    }

    if records.is_empty() {
        bounds_min = [0.0; 3];
        bounds_max = [0.0; 3];
    }

    let cmp_desc = |a: &SplatRecord, b: &SplatRecord| -> Ordering {
        b.importance
            .total_cmp(&a.importance)
            .then_with(|| a.orig_idx.cmp(&b.orig_idx))
    };
    if max_splats > 0 && records.len() > max_splats {
        // O(N) partial selection before sorting only the kept top-K records.
        records.select_nth_unstable_by(max_splats, cmp_desc);
        records.truncate(max_splats);
    }
    records.sort_unstable_by(cmp_desc);

    let scale_rgb_255 = irgb.is_some() && max_raw_rgb > 1.5;
    let n_out = records.len();
    let mut out_buf = Vec::with_capacity(n_out * SPLAT_RECORD_BYTES);
    for r in &records {
        for &v in &r.pos {
            out_buf.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &r.scale {
            out_buf.extend_from_slice(&v.to_le_bytes());
        }
        for &c_raw in &r.rgb_raw {
            let c = if scale_rgb_255 {
                (c_raw / 255.0).clamp(0.0, 1.0)
            } else {
                c_raw.clamp(0.0, 1.0)
            };
            out_buf.push(((c as f64) * 255.0).round_ties_even().clamp(0.0, 255.0) as u8);
        }
        out_buf.push(((r.alpha as f64) * 255.0).round_ties_even().clamp(0.0, 255.0) as u8);
        for &q in &r.rot {
            out_buf.push((q * 128.0 + 128.0).round_ties_even().clamp(0.0, 255.0) as u8);
        }
    }

    write_atomic(output_path, &out_buf)?;
    Ok(SplatExportSummary {
        input_splats,
        exported_splats: n_out,
        size_bytes: out_buf.len(),
        coordinate_frame: coord_frame,
        bounds_min,
        bounds_max,
    })
}

fn write_atomic(output_path: &Path, data: &[u8]) -> Result<(), String> {
    if let Some(parent) = output_path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("Failed creating output dir: {e}"))?;
        }
    }
    let mut tmp_os = OsString::from(output_path.as_os_str());
    tmp_os.push(".tmp");
    let tmp_path = PathBuf::from(tmp_os);
    fs::write(&tmp_path, data).map_err(|e| format!("Failed writing splat temp file: {e}"))?;
    fs::rename(&tmp_path, output_path).map_err(|e| format!("Failed replacing splat file: {e}"))?;
    Ok(())
}

#[cfg(feature = "extension-module")]
fn extract_sim3_matrix(obj: Option<&Bound<'_, PyAny>>) -> PyResult<Option<[f64; 16]>> {
    let Some(val) = obj else { return Ok(None) };
    if val.is_none() {
        return Ok(None);
    }
    let flat_vals: Vec<f64> = if let Ok(v) = val.extract::<Vec<f64>>() {
        v
    } else if let Ok(rows) = val.extract::<Vec<Vec<f64>>>() {
        rows.into_iter().flatten().collect()
    } else {
        val.call_method0("tolist")?
            .extract::<Vec<Vec<f64>>>()?
            .into_iter()
            .flatten()
            .collect()
    };
    if flat_vals.len() != 16 {
        return Err(PyValueError::new_err("sim3_matrix must have 16 elements (4x4)"));
    }
    let mut mat = [0.0f64; 16];
    mat.copy_from_slice(&flat_vals);
    Ok(Some(mat))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (ply_path, output_path, sim3_matrix = None, convert_lingtu_to_gltf_yup = true, min_opacity = 0.02, max_splats = 500_000))]
pub fn ply_to_splat(
    py: Python<'_>,
    ply_path: &str,
    output_path: &str,
    sim3_matrix: Option<&Bound<'_, PyAny>>,
    convert_lingtu_to_gltf_yup: bool,
    min_opacity: f64,
    max_splats: usize,
) -> PyResult<Py<PyAny>> {
    let sim3 = extract_sim3_matrix(sim3_matrix)?;
    let ply = PathBuf::from(ply_path);
    let out = PathBuf::from(output_path);
    let summary = py
        .detach(|| {
            ply_to_splat_core(
                &ply,
                &out,
                sim3,
                convert_lingtu_to_gltf_yup,
                min_opacity,
                max_splats,
            )
        })
        .map_err(PyValueError::new_err)?;

    let bmin = PyList::new(py, summary.bounds_min)?;
    let bmax = PyList::new(py, summary.bounds_max)?;
    let tup = PyTuple::new(
        py,
        [
            summary.input_splats.into_pyobject(py)?.into_any(),
            summary.exported_splats.into_pyobject(py)?.into_any(),
            summary.size_bytes.into_pyobject(py)?.into_any(),
            summary.coordinate_frame.into_pyobject(py)?.into_any(),
            bmin.into_any(),
            bmax.into_any(),
        ],
    )?;
    Ok(tup.into_any().unbind())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packs_binary_ply_with_yup_and_opacity_filter() {
        let dir = std::env::temp_dir().join(format!("lingtu_splat_test_{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let ply = dir.join("raw.ply");
        let splat = dir.join("scene.splat");

        let hdr = concat!(
            "ply\nformat binary_little_endian 1.0\nelement vertex 2\n",
            "property float x\nproperty float y\nproperty float z\n",
            "property float f_dc_0\nproperty float f_dc_1\nproperty float f_dc_2\n",
            "property float opacity\n",
            "property float scale_0\nproperty float scale_1\nproperty float scale_2\n",
            "property float rot_0\nproperty float rot_1\nproperty float rot_2\nproperty float rot_3\n",
            "end_header\n"
        );
        let mut bytes = hdr.as_bytes().to_vec();
        let v0: [f32; 14] = [
            1.0, 2.0, 3.0,
            ((0.8 - 0.5) / SH_C0) as f32,
            ((0.4 - 0.5) / SH_C0) as f32,
            ((0.2 - 0.5) / SH_C0) as f32,
            3.0,
            0.10f32.ln(), 0.20f32.ln(), 0.30f32.ln(),
            1.0, 0.0, 0.0, 0.0,
        ];
        let v1: [f32; 14] = [
            5.0, 6.0, 7.0, 0.0, 0.0, 0.0, -8.0, -3.0, -3.0, -3.0, 1.0, 0.0, 0.0, 0.0,
        ];
        for v in v0.iter().chain(v1.iter()) {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        fs::write(&ply, &bytes).unwrap();

        let st = ply_to_splat_core(&ply, &splat, None, true, 0.05, 100).unwrap();
        assert_eq!(st.input_splats, 2);
        assert_eq!(st.exported_splats, 1);
        assert_eq!(st.size_bytes, 32);
        assert_eq!(st.coordinate_frame, "gltf_yup");
        let raw = fs::read(&splat).unwrap();
        let x = f32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]);
        let y = f32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
        let z = f32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]);
        assert!((x - 1.0).abs() < 1e-5);
        assert!((y - 3.0).abs() < 1e-5);
        assert!((z - (-2.0)).abs() < 1e-5);
        let _ = fs::remove_dir_all(&dir);
    }
}
