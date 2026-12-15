//! Fast pure-Rust top-down BGR rasterization kernels for minimap and semantic top-down views.

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyBuffer, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::image_ops::{
    bilinear_resize_bgr_axes, build_bilinear_axis, BilinearAxis,
};
#[cfg(feature = "extension-module")]
use crate::py_array::{make_u8_array_shape, read_f64_vec, read_i64_vec, read_u8_vec};

pub(crate) struct BgrCanvas<'a> {
    pub(crate) buf: &'a mut [u8],
    pub(crate) w: usize,
    pub(crate) h: usize,
}

impl<'a> BgrCanvas<'a> {
    #[inline]
    pub(crate) fn set_px(&mut self, x: isize, y: isize, c: [u8; 3]) {
        if x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h {
            let off = ((y as usize) * self.w + (x as usize)) * 3;
            self.buf[off] = c[0];
            self.buf[off + 1] = c[1];
            self.buf[off + 2] = c[2];
        }
    }

    fn fill_rect(&mut self, x0: isize, y0: isize, x1: isize, y1: isize, c: [u8; 3]) {
        let xa = x0.max(0) as usize;
        let ya = y0.max(0) as usize;
        let xb = (x1 + 1).min(self.w as isize).max(0) as usize;
        let yb = (y1 + 1).min(self.h as isize).max(0) as usize;
        for y in ya..yb {
            let row = y * self.w * 3;
            for x in xa..xb {
                let off = row + x * 3;
                self.buf[off] = c[0];
                self.buf[off + 1] = c[1];
                self.buf[off + 2] = c[2];
            }
        }
    }

    pub(crate) fn draw_line(
        &mut self,
        x0: isize,
        y0: isize,
        x1: isize,
        y1: isize,
        c: [u8; 3],
        thickness: isize,
    ) {
        let mut x = x0;
        let mut y = y0;
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        let rad = (thickness - 1).max(0);
        loop {
            if rad == 0 {
                self.set_px(x, y, c);
            } else {
                for oy in -rad..=rad {
                    for ox in -rad..=rad {
                        if ox * ox + oy * oy <= rad * rad + 1 {
                            self.set_px(x + ox, y + oy, c);
                        }
                    }
                }
            }
            if x == x1 && y == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x += sx;
            }
            if e2 <= dx {
                err += dx;
                y += sy;
            }
        }
    }

    pub(crate) fn draw_circle_filled(&mut self, cx: isize, cy: isize, rad: isize, c: [u8; 3]) {
        let r2 = rad * rad + rad / 2;
        for dy in -rad..=rad {
            for dx in -rad..=rad {
                if dx * dx + dy * dy <= r2 {
                    self.set_px(cx + dx, cy + dy, c);
                }
            }
        }
    }

    fn draw_circle_blend(&mut self, cx: isize, cy: isize, rad: isize, c: [u8; 3], alpha_256: u32) {
        let r2 = rad * rad;
        let y0 = (cy - rad).max(0);
        let y1 = (cy + rad).min((self.h as isize) - 1);
        let inv = 256 - alpha_256;
        let c0 = c[0] as u32 * alpha_256 + 128;
        let c1 = c[1] as u32 * alpha_256 + 128;
        let c2 = c[2] as u32 * alpha_256 + 128;
        let w_max = (self.w as isize) - 1;
        for y in y0..=y1 {
            let dy = y - cy;
            let dx_max = ((r2 - dy * dy).max(0) as f64).sqrt().floor() as isize;
            let x0 = (cx - dx_max).max(0);
            let x1 = (cx + dx_max).min(w_max);
            if x1 < x0 {
                continue;
            }
            let row = (y as usize) * self.w * 3;
            for x in x0..=x1 {
                let off = row + (x as usize) * 3;
                self.buf[off] = ((c0 + self.buf[off] as u32 * inv) >> 8) as u8;
                self.buf[off + 1] = ((c1 + self.buf[off + 1] as u32 * inv) >> 8) as u8;
                self.buf[off + 2] = ((c2 + self.buf[off + 2] as u32 * inv) >> 8) as u8;
            }
        }
    }

    fn draw_circle_outline(&mut self, cx: isize, cy: isize, rad: isize, c: [u8; 3]) {
        if rad <= 0 {
            self.set_px(cx, cy, c);
            return;
        }
        let mut x = rad;
        let mut y = 0_isize;
        let mut err = 1 - rad;
        while x >= y {
            for &(px, py) in &[
                (cx + x, cy + y),
                (cx + y, cy + x),
                (cx - y, cy + x),
                (cx - x, cy + y),
                (cx - x, cy - y),
                (cx - y, cy - x),
                (cx + y, cy - x),
                (cx + x, cy - y),
            ] {
                self.set_px(px, py, c);
            }
            y += 1;
            if err < 0 {
                err += 2 * y + 1;
            } else {
                x -= 1;
                err += 2 * (y - x) + 1;
            }
        }
    }

    fn fill_poly(&mut self, pts: &[(isize, isize)], c: [u8; 3], alpha_256: Option<u32>) {
        let mut nodes: Vec<isize> = Vec::with_capacity(pts.len());
        self.fill_poly_scratch(pts, c, alpha_256, &mut nodes);
    }

    fn fill_poly_scratch(
        &mut self,
        pts: &[(isize, isize)],
        c: [u8; 3],
        alpha_256: Option<u32>,
        nodes: &mut Vec<isize>,
    ) {
        if pts.len() < 3 {
            return;
        }
        let min_y = pts.iter().map(|p| p.1).min().unwrap_or(0).max(0);
        let max_y = pts
            .iter()
            .map(|p| p.1)
            .max()
            .unwrap_or(0)
            .min((self.h as isize) - 1);
        if max_y < min_y {
            return;
        }
        let n = pts.len();

        for y in min_y..=max_y {
            nodes.clear();
            let mut j = n - 1;
            for i in 0..n {
                let yi = pts[i].1;
                let yj = pts[j].1;
                if (yi < y && yj >= y) || (yj < y && yi >= y) {
                    let x = pts[i].0 + ((y - yi) * (pts[j].0 - pts[i].0)) / (yj - yi);
                    nodes.push(x);
                }
                j = i;
            }
            if nodes.len() == 2 {
                if nodes[0] > nodes[1] {
                    nodes.swap(0, 1);
                }
            } else if nodes.len() > 2 {
                nodes.sort_unstable();
            }
            let row = (y as usize) * self.w * 3;
            for pair in nodes.chunks_exact(2) {
                let x0 = pair[0].max(0) as usize;
                let x1 = pair[1].min((self.w as isize) - 1).max(-1);
                if x1 < 0 || (x1 as usize) < x0 {
                    continue;
                }
                let x1_u = x1 as usize;
                match alpha_256 {
                    Some(a) => {
                        let inv = 256 - a;
                        let c0 = c[0] as u32 * a + 128;
                        let c1 = c[1] as u32 * a + 128;
                        let c2 = c[2] as u32 * a + 128;
                        for x in x0..=x1_u {
                            let off = row + x * 3;
                            self.buf[off] = ((c0 + self.buf[off] as u32 * inv) >> 8) as u8;
                            self.buf[off + 1] =
                                ((c1 + self.buf[off + 1] as u32 * inv) >> 8) as u8;
                            self.buf[off + 2] =
                                ((c2 + self.buf[off + 2] as u32 * inv) >> 8) as u8;
                        }
                    }
                    None => {
                        for x in x0..=x1_u {
                            let off = row + x * 3;
                            self.buf[off] = c[0];
                            self.buf[off + 1] = c[1];
                            self.buf[off + 2] = c[2];
                        }
                    }
                }
            }
        }
    }

    pub(crate) fn draw_arrow(&mut self, x0: isize, y0: isize, x1: isize, y1: isize, c: [u8; 3], tip_frac: f64) {
        self.draw_line(x0, y0, x1, y1, c, 2);
        let dx = (x1 - x0) as f64;
        let dy = (y1 - y0) as f64;
        let len = dx.hypot(dy);
        if len < 1.0 {
            return;
        }
        let ang = dy.atan2(dx);
        let tip_len = (len * tip_frac).max(3.0);
        for sign in [-1.0_f64, 1.0_f64] {
            let a = ang + std::f64::consts::PI - sign * 0.45;
            let tx = x1 + (tip_len * a.cos()).round() as isize;
            let ty = y1 + (tip_len * a.sin()).round() as isize;
            self.draw_line(x1, y1, tx, ty, c, 2);
        }
    }

    fn draw_diamond(&mut self, cx: isize, cy: isize, size: isize, c: [u8; 3]) {
        let half = (size / 2).max(2);
        self.draw_line(cx, cy - half, cx + half, cy, c, 2);
        self.draw_line(cx + half, cy, cx, cy + half, c, 2);
        self.draw_line(cx, cy + half, cx - half, cy, c, 2);
        self.draw_line(cx - half, cy, cx, cy - half, c, 2);
    }

    fn draw_text(&mut self, x0: isize, y0: isize, text: &str, c: [u8; 3]) {
        let mut cx = x0;
        for b in text.bytes() {
            let glyph = glyph_3x5(b);
            for (row, &bits) in glyph.iter().enumerate() {
                for col in 0..3 {
                    if (bits >> (2 - col)) & 1 != 0 {
                        self.set_px(cx + col as isize, y0 + row as isize, c);
                    }
                }
            }
            cx += 4;
        }
    }
}

/// Compact 3x5 bitmap font (rows packed into lowest 3 bits) for crisp zero-dep map labels.
#[inline]
fn glyph_3x5(ch: u8) -> [u8; 5] {
    match ch {
        b'0' | b'O' => [0b111, 0b101, 0b101, 0b101, 0b111],
        b'1' => [0b010, 0b110, 0b010, 0b010, 0b111],
        b'2' => [0b111, 0b001, 0b111, 0b100, 0b111],
        b'3' => [0b111, 0b001, 0b111, 0b001, 0b111],
        b'4' => [0b101, 0b101, 0b111, 0b001, 0b001],
        b'5' | b'S' => [0b111, 0b100, 0b111, 0b001, 0b111],
        b'6' => [0b111, 0b100, 0b111, 0b101, 0b111],
        b'7' => [0b111, 0b001, 0b001, 0b010, 0b010],
        b'8' => [0b111, 0b101, 0b111, 0b101, 0b111],
        b'9' => [0b111, 0b101, 0b111, 0b001, 0b111],
        b'A' | b'a' => [0b010, 0b101, 0b111, 0b101, 0b101],
        b'B' | b'b' => [0b110, 0b101, 0b110, 0b101, 0b110],
        b'C' | b'c' => [0b011, 0b100, 0b100, 0b100, 0b011],
        b'D' | b'd' => [0b110, 0b101, 0b101, 0b101, 0b110],
        b'E' | b'e' => [0b111, 0b100, 0b110, 0b100, 0b111],
        b'F' | b'f' => [0b111, 0b100, 0b110, 0b100, 0b100],
        b'G' | b'g' => [0b011, 0b100, 0b101, 0b101, 0b011],
        b'H' | b'h' => [0b101, 0b101, 0b111, 0b101, 0b101],
        b'I' | b'i' => [0b111, 0b010, 0b010, 0b010, 0b111],
        b'J' | b'j' => [0b001, 0b001, 0b001, 0b101, 0b010],
        b'K' | b'k' => [0b101, 0b101, 0b110, 0b101, 0b101],
        b'L' | b'l' => [0b100, 0b100, 0b100, 0b100, 0b111],
        b'M' | b'm' => [0b101, 0b111, 0b111, 0b101, 0b101],
        b'N' | b'n' => [0b101, 0b111, 0b111, 0b111, 0b101],
        b'o' => [0b000, 0b010, 0b101, 0b101, 0b010],
        b'P' | b'p' => [0b110, 0b101, 0b110, 0b100, 0b100],
        b'Q' | b'q' => [0b111, 0b101, 0b101, 0b111, 0b001],
        b'R' | b'r' => [0b110, 0b101, 0b110, 0b101, 0b101],
        b's' => [0b011, 0b100, 0b010, 0b001, 0b110],
        b'T' | b't' => [0b111, 0b010, 0b010, 0b010, 0b010],
        b'U' | b'u' => [0b101, 0b101, 0b101, 0b101, 0b111],
        b'V' | b'v' => [0b101, 0b101, 0b101, 0b101, 0b010],
        b'W' | b'w' => [0b101, 0b101, 0b111, 0b111, 0b101],
        b'X' | b'x' => [0b101, 0b101, 0b010, 0b101, 0b101],
        b'Y' | b'y' => [0b101, 0b101, 0b010, 0b010, 0b010],
        b'Z' | b'z' => [0b111, 0b001, 0b010, 0b100, 0b111],
        b'-' => [0b000, 0b000, 0b111, 0b000, 0b000],
        b'+' => [0b000, 0b010, 0b111, 0b010, 0b000],
        b'=' => [0b000, 0b111, 0b000, 0b111, 0b000],
        b'.' => [0b000, 0b000, 0b000, 0b000, 0b010],
        b',' => [0b000, 0b000, 0b000, 0b010, 0b100],
        b'(' => [0b010, 0b100, 0b100, 0b100, 0b010],
        b')' => [0b010, 0b001, 0b001, 0b001, 0b010],
        b'|' => [0b010, 0b010, 0b010, 0b010, 0b010],
        b':' => [0b000, 0b010, 0b000, 0b010, 0b000],
        b'/' => [0b001, 0b001, 0b010, 0b100, 0b100],
        b'_' => [0b000, 0b000, 0b000, 0b000, 0b111],
        _ => [0b000, 0b000, 0b000, 0b000, 0b000],
    }
}

/// Abstract read-only byte occupancy grid supporting zero-copy PyBuffer or owned Vec<u8>.
pub(crate) enum OccSlice<'a> {
    Borrowed(&'a [u8]),
    #[cfg(feature = "extension-module")]
    Cells(&'a [ReadOnlyCell<u8>]),
    #[cfg(feature = "extension-module")]
    Owned(Vec<u8>),
}

impl OccSlice<'_> {
    #[inline]
    fn len(&self) -> usize {
        match self {
            OccSlice::Borrowed(s) => s.len(),
            #[cfg(feature = "extension-module")]
            OccSlice::Cells(c) => c.len(),
            #[cfg(feature = "extension-module")]
            OccSlice::Owned(v) => v.len(),
        }
    }
}

#[cfg(feature = "extension-module")]
pub(crate) enum OccGridBacking {
    #[allow(deprecated)]
    U8Buf(PyBuffer<u8>, usize, usize),
    Owned(Vec<u8>, usize, usize),
}

#[cfg(feature = "extension-module")]
impl OccGridBacking {
    #[allow(deprecated)]
    pub(crate) fn as_slice<'a>(&'a self, py: Python<'a>) -> OccSlice<'a> {
        match self {
            OccGridBacking::U8Buf(b, h, w) => match b.as_slice(py) {
                Some(s) if s.len() >= h * w => OccSlice::Cells(s),
                _ => OccSlice::Owned(b.to_vec(py).unwrap_or_default()),
            },
            OccGridBacking::Owned(v, _, _) => OccSlice::Borrowed(v.as_slice()),
        }
    }

    pub(crate) fn dims(&self) -> (usize, usize) {
        match self {
            OccGridBacking::U8Buf(_, h, w) | OccGridBacking::Owned(_, h, w) => (*h, *w),
        }
    }
}

#[cfg(feature = "extension-module")]
pub(crate) fn read_occ_grid_view(obj: &Bound<'_, PyAny>) -> PyResult<OccGridBacking> {
    let shape: Vec<usize> = obj.getattr("shape")?.extract()?;
    if shape.len() != 2 {
        return Err(PyValueError::new_err("occ_grid must be 2D (height, width)"));
    }
    let (oh, ow) = (shape[0], shape[1]);
    let py = obj.py();
    if let Ok(untyped) = PyUntypedBuffer::get(obj) {
        match ElementType::from_format(untyped.format()) {
            ElementType::UnsignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<u8>() {
                    if b.is_c_contiguous() {
                        return Ok(OccGridBacking::U8Buf(b, oh, ow));
                    }
                    return Ok(OccGridBacking::Owned(b.to_vec(py)?, oh, ow));
                }
            }
            ElementType::SignedInteger { bytes: 1 } => {
                if let Ok(b) = untyped.into_typed::<i8>() {
                    let mapped = b
                        .to_vec(py)?
                        .into_iter()
                        .map(|v| if v < 0 { 0 } else if v == 0 { 1 } else { 2 })
                        .collect();
                    return Ok(OccGridBacking::Owned(mapped, oh, ow));
                }
            }
            _ => {}
        }
    }
    let raw = read_u8_vec(obj)?;
    Ok(OccGridBacking::Owned(raw, oh, ow))
}

/// Render heading-up exploration minimap into `(sz, sz, 3)` BGR bytes.
#[allow(clippy::too_many_arguments)]
pub fn render_minimap_core(
    rx: f64,
    ry: f64,
    ryaw: f64,
    cand_xy: &[f64],
    cand_labels: &[String],
    views_xyyrf: &[f64],
    visited_xy: &[f64],
    rejected_xy: &[f64],
    demoted_xy: &[f64],
    size: usize,
    range_m: f64,
) -> (usize, Vec<u8>) {
    let sz = size.max(160);
    let rng = range_m.max(4.0);
    let mut buf = vec![24_u8; sz * sz * 3];
    let mut cv = BgrCanvas {
        buf: &mut buf,
        w: sz,
        h: sz,
    };

    let cos_y = ryaw.cos();
    let sin_y = ryaw.sin();
    let cx = (sz / 2) as f64;
    let cy = ((sz as f64) * 0.58).round_ties_even();
    let scale = ((sz as f64) * 0.44) / rng;

    let to_px = |wx: f64, wy: f64| -> (isize, isize) {
        let dx = wx - rx;
        let dy = wy - ry;
        let fwd = dx * cos_y + dy * sin_y;
        let right = dx * sin_y - dy * cos_y;
        (
            (cx + right * scale).round_ties_even() as isize,
            (cy - fwd * scale).round_ties_even() as isize,
        )
    };

    let n_views = views_xyyrf.len() / 5;
    let v_start = n_views.saturating_sub(48);
    let mut poly = Vec::with_capacity(6);
    let mut poly_nodes = Vec::with_capacity(6);
    for vi in v_start..n_views {
        let row = &views_xyyrf[vi * 5..vi * 5 + 5];
        let (vx, vy, vyaw) = (row[0], row[1], row[2]);
        let vrng = row[3].clamp(1.5, 14.0);
        let vfov = row[4].clamp(0.3, std::f64::consts::PI);
        if !(vx.is_finite() && vy.is_finite() && vyaw.is_finite()) {
            continue;
        }
        poly.clear();
        poly.push(to_px(vx, vy));
        for k in 0..5 {
            let ang = vyaw - 0.5 * vfov + vfov * ((k as f64) / 4.0);
            poly.push(to_px(vx + vrng * ang.cos(), vy + vrng * ang.sin()));
        }
        cv.fill_poly_scratch(&poly, [75, 88, 92], Some(72), &mut poly_nodes);
    }

    let cx_i = cx as isize;
    let cy_i = cy as isize;
    for r_m in [5.0_f64, 10.0, 15.0] {
        let rad = (r_m * scale).round_ties_even() as isize;
        if rad > 8 && rad < (sz as isize) {
            cv.draw_circle_outline(cx_i, cy_i, rad, [48, 54, 62]);
            if cy_i - rad > 14 {
                cv.draw_text(cx_i + 4, cy_i - rad - 7, &format!("{}m", r_m as i32), [120, 130, 140]);
            }
        }
    }

    if n_views >= v_start + 2 {
        for vi in v_start..(n_views - 1) {
            let p0 = to_px(views_xyyrf[vi * 5], views_xyyrf[vi * 5 + 1]);
            let p1 = to_px(views_xyyrf[(vi + 1) * 5], views_xyyrf[(vi + 1) * 5 + 1]);
            cv.draw_line(p0.0, p0.1, p1.0, p1.1, [190, 140, 60], 1);
        }
    }

    let n_vis = visited_xy.len() / 2;
    for gi in n_vis.saturating_sub(12)..n_vis {
        let p = to_px(visited_xy[gi * 2], visited_xy[gi * 2 + 1]);
        cv.draw_circle_filled(p.0, p.1, 3, [160, 130, 70]);
    }

    let n_dem = demoted_xy.len() / 2;
    for di in n_dem.saturating_sub(8)..n_dem {
        let p = to_px(demoted_xy[di * 2], demoted_xy[di * 2 + 1]);
        cv.draw_circle_outline(p.0, p.1, 6, [90, 170, 200]);
    }

    let n_rej = rejected_xy.len() / 2;
    for ri in n_rej.saturating_sub(8)..n_rej {
        let (px, py) = to_px(rejected_xy[ri * 2], rejected_xy[ri * 2 + 1]);
        cv.draw_line(px - 5, py - 5, px + 5, py + 5, [60, 60, 235], 2);
        cv.draw_line(px - 5, py + 5, px + 5, py - 5, [60, 60, 235], 2);
    }

    let n_cands = (cand_xy.len() / 2).min(cand_labels.len());
    let sz_i = sz as isize;
    for ci in 0..n_cands {
        let (ux, uy) = to_px(cand_xy[ci * 2], cand_xy[ci * 2 + 1]);
        let px = ux.clamp(18, sz_i - 18);
        let py = uy.clamp(24, sz_i - 18);
        cv.draw_circle_filled(px, py, 10, [25, 215, 255]);
        cv.draw_circle_outline(px, py, 11, [20, 20, 20]);
        let lbl: String = cand_labels[ci].chars().take(2).collect();
        cv.draw_text(px - 4, py - 2, &lbl, [15, 15, 15]);
    }

    let tri = [(cx_i, cy_i - 9), (cx_i - 6, cy_i + 6), (cx_i + 6, cy_i + 6)];
    cv.fill_poly(&tri, [80, 235, 110], None);
    cv.draw_text(6, 10, "TOP-DOWN (FWD UP)", [210, 220, 230]);

    (sz, buf)
}

/// Render north-up metric semantic top-down map into `(sz, sz, 3)` BGR bytes.
#[allow(clippy::too_many_arguments)]
pub fn render_semantic_topdown_core(
    rx: f64,
    ry: f64,
    ryaw: f64,
    cx: f64,
    cy: f64,
    eff_range: f64,
    size_px: usize,
    snap_xyyaw: &[f64],
    snap_tags: &[String],
    cluster_xy: &[f64],
    cluster_tags: &[String],
    lm_xy: &[f64],
    lm_is_doorway: &[u8],
    lm_bgr: &[u8],
    lm_tags: &[String],
    visited_xy: &[f64],
    visited_ids: &[i64],
    occ_grid: Option<(&[u8], usize, usize, f64, f64, f64)>,
    frontier_xy: &[f64],
    rejected_xy: &[f64],
) -> (usize, Vec<u8>) {
    let occ_wrapped = occ_grid.map(|(s, h, w, ox, oy, res)| (OccSlice::Borrowed(s), h, w, ox, oy, res));
    render_semantic_topdown_slice(
        rx,
        ry,
        ryaw,
        cx,
        cy,
        eff_range,
        size_px,
        snap_xyyaw,
        snap_tags,
        cluster_xy,
        cluster_tags,
        lm_xy,
        lm_is_doorway,
        lm_bgr,
        lm_tags,
        visited_xy,
        visited_ids,
        occ_wrapped,
        frontier_xy,
        rejected_xy,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn render_semantic_topdown_slice(
    rx: f64,
    ry: f64,
    ryaw: f64,
    cx: f64,
    cy: f64,
    eff_range: f64,
    size_px: usize,
    snap_xyyaw: &[f64],
    snap_tags: &[String],
    cluster_xy: &[f64],
    cluster_tags: &[String],
    lm_xy: &[f64],
    lm_is_doorway: &[u8],
    lm_bgr: &[u8],
    lm_tags: &[String],
    visited_xy: &[f64],
    visited_ids: &[i64],
    occ_grid: Option<(OccSlice<'_>, usize, usize, f64, f64, f64)>,
    frontier_xy: &[f64],
    rejected_xy: &[f64],
) -> (usize, Vec<u8>) {
    let sz = size_px.max(256);
    let mut buf = vec![24_u8; sz * sz * 3];
    let half = 0.5 * (sz as f64);
    let scale = ((sz as f64) * 0.44) / eff_range.max(1e-6);

    // Precompute valid pixel spans, paint free space directly without inner enum matches, and collect walls once.
    let mut occ_walls: Vec<(usize, usize)> = Vec::new();
    let has_occ = if let Some((occ, occ_h, occ_w, ox, oy, res)) = occ_grid {
        if occ_h > 0 && occ_w > 0 && res > 0.0 && occ.len() >= occ_h * occ_w {
            let inv_res = 1.0 / res;
            let inv_scale = 1.0 / scale;
            let mut valid_cols: Vec<(usize, usize)> = Vec::with_capacity(sz);
            for px in 0..sz {
                let wy = cy - ((px as f64) - half) * inv_scale;
                let iy = ((wy - oy) * inv_res).floor() as isize;
                if iy >= 0 && (iy as usize) < occ_h {
                    valid_cols.push((px, (iy as usize) * occ_w));
                }
            }
            let mut valid_rows: Vec<(usize, usize)> = Vec::with_capacity(sz);
            for py in 0..sz {
                let wx = cx - ((py as f64) - half) * inv_scale;
                let ix = ((wx - ox) * inv_res).floor() as isize;
                if ix >= 0 && (ix as usize) < occ_w {
                    valid_rows.push((py, ix as usize));
                }
            }
            match occ {
                OccSlice::Borrowed(s) => {
                    for &(py, ix_u) in &valid_rows {
                        let row_bytes = &mut buf[py * sz * 3..(py + 1) * sz * 3];
                        for &(px, row_off) in &valid_cols {
                            let val = s[row_off + ix_u];
                            if val == 1 {
                                let off = px * 3;
                                row_bytes[off] = 50;
                                row_bytes[off + 1] = 58;
                                row_bytes[off + 2] = 68;
                            } else if val >= 2 {
                                occ_walls.push((py, px));
                            }
                        }
                    }
                }
                #[cfg(feature = "extension-module")]
                OccSlice::Cells(c) => {
                    for &(py, ix_u) in &valid_rows {
                        let row_bytes = &mut buf[py * sz * 3..(py + 1) * sz * 3];
                        for &(px, row_off) in &valid_cols {
                            let val = c[row_off + ix_u].get();
                            if val == 1 {
                                let off = px * 3;
                                row_bytes[off] = 50;
                                row_bytes[off + 1] = 58;
                                row_bytes[off + 2] = 68;
                            } else if val >= 2 {
                                occ_walls.push((py, px));
                            }
                        }
                    }
                }
                #[cfg(feature = "extension-module")]
                OccSlice::Owned(v) => {
                    for &(py, ix_u) in &valid_rows {
                        let row_bytes = &mut buf[py * sz * 3..(py + 1) * sz * 3];
                        for &(px, row_off) in &valid_cols {
                            let val = v[row_off + ix_u];
                            if val == 1 {
                                let off = px * 3;
                                row_bytes[off] = 50;
                                row_bytes[off + 1] = 58;
                                row_bytes[off + 2] = 68;
                            } else if val >= 2 {
                                occ_walls.push((py, px));
                            }
                        }
                    }
                }
            }
            true
        } else {
            false
        }
    } else {
        false
    };

    let mut cv = BgrCanvas {
        buf: &mut buf,
        w: sz,
        h: sz,
    };

    let world_to_px = |wx: f64, wy: f64| -> (isize, isize) {
        (
            (half - (wy - cy) * scale).round_ties_even() as isize,
            (half - (wx - cx) * scale).round_ties_even() as isize,
        )
    };

    let sz_i = sz as isize;
    let grid_col = if has_occ { [62, 68, 78] } else { [42, 46, 54] };
    let gx_min = (((cx - eff_range * 1.05) / 2.0).floor() as isize) * 2;
    let gx_max = (((cx + eff_range * 1.05) / 2.0).ceil() as isize) * 2;
    let gy_min = (((cy - eff_range * 1.05) / 2.0).floor() as isize) * 2;
    let gy_max = (((cy + eff_range * 1.05) / 2.0).ceil() as isize) * 2;

    let mut wx = gx_min;
    while wx <= gx_max {
        let (_, py) = world_to_px(wx as f64, cy);
        if py >= 18 && py <= sz_i - 18 {
            cv.draw_line(0, py, sz_i - 1, py, grid_col, 1);
            cv.draw_text(6, py - 7, &format!("x={wx}"), [115, 125, 140]);
        }
        wx += 2;
    }
    let mut wy = gy_min;
    while wy <= gy_max {
        let (px, _) = world_to_px(cx, wy as f64);
        if px >= 18 && px <= sz_i - 18 {
            cv.draw_line(px, 0, px, sz_i - 1, grid_col, 1);
            cv.draw_text(px + 3, sz_i - 12, &format!("y={wy}"), [115, 125, 140]);
        }
        wy += 2;
    }

    for tick in [250_usize, 500, 750] {
        let t = ((tick as f64) * 0.001 * (sz as f64)).round_ties_even() as isize;
        cv.draw_line(t, 0, t, 10, [150, 165, 185], 1);
        cv.draw_line(sz_i - 10, t, sz_i - 1, t, [150, 165, 185], 1);
        let label = tick.to_string();
        cv.draw_text(t - 10, 14, &label, [175, 190, 210]);
        cv.draw_text(sz_i - 28, t - 2, &label, [175, 190, 210]);
    }

    let n_snaps = snap_xyyaw.len() / 3;
    let fov = 65.0_f64.to_radians();
    let mut poly = Vec::with_capacity(6);
    let mut poly_nodes = Vec::with_capacity(6);
    for si in 0..n_snaps {
        let (sx, sy, syaw) = (snap_xyyaw[si * 3], snap_xyyaw[si * 3 + 1], snap_xyyaw[si * 3 + 2]);
        poly.clear();
        poly.push(world_to_px(sx, sy));
        for k in 0..5 {
            let ang = syaw - 0.5 * fov + fov * ((k as f64) / 4.0);
            poly.push(world_to_px(sx + 3.2 * ang.cos(), sy + 3.2 * ang.sin()));
        }
        cv.fill_poly_scratch(&poly, [78, 92, 98], Some(64), &mut poly_nodes);
    }
    if n_snaps >= 2 {
        for si in 0..(n_snaps - 1) {
            let p0 = world_to_px(snap_xyyaw[si * 3], snap_xyyaw[si * 3 + 1]);
            let p1 = world_to_px(snap_xyyaw[(si + 1) * 3], snap_xyyaw[(si + 1) * 3 + 1]);
            cv.draw_line(p0.0, p0.1, p1.0, p1.1, [170, 130, 60], 1);
        }
    }
    let snap_stride = (n_snaps / 6).max(1);
    for si in 0..n_snaps {
        if si % snap_stride == 0 || si + 1 == n_snaps {
            let (sx, sy) = world_to_px(snap_xyyaw[si * 3], snap_xyyaw[si * 3 + 1]);
            if sx >= 20 && sx <= sz_i - 48 && sy >= 24 && sy <= sz_i - 20 {
                cv.draw_circle_filled(sx, sy, 3, [190, 215, 240]);
                if si < snap_tags.len() {
                    cv.draw_text(sx + 5, sy - 6, &snap_tags[si], [180, 205, 230]);
                }
            }
        }
    }

    let n_clusters = (cluster_xy.len() / 2).min(cluster_tags.len()).min(6);
    let rad_px = (2.4 * scale).round_ties_even().max(24.0) as isize;
    for ci in 0..n_clusters {
        if !cluster_tags[ci].eq_ignore_ascii_case("AREA") {
            let (rcx, rcy) = world_to_px(cluster_xy[ci * 2], cluster_xy[ci * 2 + 1]);
            cv.draw_circle_blend(rcx, rcy, rad_px, [65, 85, 65], 61);
        }
    }
    for ci in 0..n_clusters {
        let (rcx, rcy) = world_to_px(cluster_xy[ci * 2], cluster_xy[ci * 2 + 1]);
        if rcx >= 10 && rcx <= sz_i - 60 && rcy >= 30 && rcy <= sz_i - 20 {
            let tag: String = cluster_tags[ci].chars().take(12).collect();
            cv.draw_text(rcx - 24, rcy - 2, &tag, [165, 240, 175]);
        }
    }

    for &(py, px) in &occ_walls {
        let off = (py * sz + px) * 3;
        cv.buf[off] = 195;
        cv.buf[off + 1] = 205;
        cv.buf[off + 2] = 215;
    }

    let n_front = (frontier_xy.len() / 2).min(24);
    for fi in 0..n_front {
        let (fx, fy) = world_to_px(frontier_xy[fi * 2], frontier_xy[fi * 2 + 1]);
        if fx >= 12 && fx <= sz_i - 12 && fy >= 24 && fy <= sz_i - 14 {
            cv.draw_circle_filled(fx, fy, 5, [25, 215, 255]);
            cv.draw_circle_outline(fx, fy, 6, [18, 18, 18]);
            cv.draw_text(fx + 7, fy - 2, &format!("F{fi}"), [25, 215, 255]);
        }
    }

    let n_rej = (rejected_xy.len() / 2).min(24);
    for ri in 0..n_rej {
        let (rx_p, ry_p) = world_to_px(rejected_xy[ri * 2], rejected_xy[ri * 2 + 1]);
        if rx_p >= 10 && rx_p <= sz_i - 10 && ry_p >= 22 && ry_p <= sz_i - 10 {
            cv.draw_line(rx_p - 5, ry_p - 5, rx_p + 5, ry_p + 5, [60, 60, 235], 2);
            cv.draw_line(rx_p - 5, ry_p + 5, rx_p + 5, ry_p - 5, [60, 60, 235], 2);
        }
    }

    let n_lm = (lm_xy.len() / 2)
        .min(lm_is_doorway.len())
        .min(lm_bgr.len() / 3)
        .min(lm_tags.len())
        .min(32);
    for li in 0..n_lm {
        let (nx, ny) = world_to_px(lm_xy[li * 2], lm_xy[li * 2 + 1]);
        if nx < 12 || nx > sz_i - 12 || ny < 24 || ny > sz_i - 14 {
            continue;
        }
        let col = [lm_bgr[li * 3], lm_bgr[li * 3 + 1], lm_bgr[li * 3 + 2]];
        if lm_is_doorway[li] != 0 {
            cv.draw_diamond(nx, ny, 10, col);
        } else {
            cv.draw_circle_filled(nx, ny, 5, col);
            cv.draw_circle_outline(nx, ny, 6, [18, 18, 18]);
        }
        cv.draw_text(nx + 7, ny - 2, &lm_tags[li], col);
    }

    let n_vis = (visited_xy.len() / 2).min(visited_ids.len()).min(32);
    for vi in 0..n_vis {
        let (vx, vy) = world_to_px(visited_xy[vi * 2], visited_xy[vi * 2 + 1]);
        if vx >= 12 && vx <= sz_i - 28 && vy >= 24 && vy <= sz_i - 12 {
            cv.draw_circle_outline(vx, vy, 4, [255, 195, 95]);
            cv.draw_text(vx + 5, vy - 5, &format!("N{}", visited_ids[vi]), [255, 195, 95]);
        }
    }

    let (rpx, rpy) = world_to_px(rx, ry);
    let (hx, hy) = world_to_px(rx + 0.85 * ryaw.cos(), ry + 0.85 * ryaw.sin());
    cv.draw_circle_filled(rpx, rpy, 7, [60, 235, 90]);
    cv.draw_circle_outline(rpx, rpy, 8, [18, 22, 18]);
    cv.draw_arrow(rpx, rpy, hx, hy, [40, 255, 80], 0.38);

    cv.fill_rect(0, 0, 146, 20, [18, 22, 28]);
    cv.draw_text(6, 7, "N(+X) up | W(+Y) left", [230, 238, 245]);

    (sz, buf)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (rx, ry, ryaw, cand_xy, cand_labels, views_xyyrf, visited_xy, rejected_xy, demoted_xy, size=320, range_m=18.0))]
#[allow(clippy::too_many_arguments)]
pub fn render_topdown_minimap(
    py: Python<'_>,
    rx: f64,
    ry: f64,
    ryaw: f64,
    cand_xy: &Bound<'_, PyAny>,
    cand_labels: Vec<String>,
    views_xyyrf: &Bound<'_, PyAny>,
    visited_xy: &Bound<'_, PyAny>,
    rejected_xy: &Bound<'_, PyAny>,
    demoted_xy: &Bound<'_, PyAny>,
    size: usize,
    range_m: f64,
) -> PyResult<Py<PyAny>> {
    let c_xy = read_f64_vec(cand_xy)?;
    let v_xy = read_f64_vec(views_xyyrf)?;
    let g_xy = read_f64_vec(visited_xy)?;
    let r_xy = read_f64_vec(rejected_xy)?;
    let d_xy = read_f64_vec(demoted_xy)?;
    let (sz, buf) = render_minimap_core(
        rx,
        ry,
        ryaw,
        &c_xy,
        &cand_labels,
        &v_xy,
        &g_xy,
        &r_xy,
        &d_xy,
        size,
        range_m,
    );
    make_u8_array_shape(py, &[sz, sz, 3], &buf)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (
    rx, ry, ryaw, cx, cy, eff_range, size_px,
    snap_xyyaw, snap_tags, cluster_xy, cluster_tags,
    lm_xy, lm_is_doorway, lm_bgr, lm_tags, visited_xy, visited_ids,
    occ_grid=None, occ_origin_x=0.0, occ_origin_y=0.0, occ_res_m=0.20,
    frontier_xy=None, rejected_xy=None
))]
#[allow(clippy::too_many_arguments)]
pub fn render_semantic_topdown_map(
    py: Python<'_>,
    rx: f64,
    ry: f64,
    ryaw: f64,
    cx: f64,
    cy: f64,
    eff_range: f64,
    size_px: usize,
    snap_xyyaw: &Bound<'_, PyAny>,
    snap_tags: Vec<String>,
    cluster_xy: &Bound<'_, PyAny>,
    cluster_tags: Vec<String>,
    lm_xy: &Bound<'_, PyAny>,
    lm_is_doorway: &Bound<'_, PyAny>,
    lm_bgr: &Bound<'_, PyAny>,
    lm_tags: Vec<String>,
    visited_xy: &Bound<'_, PyAny>,
    visited_ids: &Bound<'_, PyAny>,
    occ_grid: Option<&Bound<'_, PyAny>>,
    occ_origin_x: f64,
    occ_origin_y: f64,
    occ_res_m: f64,
    frontier_xy: Option<&Bound<'_, PyAny>>,
    rejected_xy: Option<&Bound<'_, PyAny>>,
) -> PyResult<Py<PyAny>> {
    let s_vals = read_f64_vec(snap_xyyaw)?;
    let c_vals = read_f64_vec(cluster_xy)?;
    let l_vals = read_f64_vec(lm_xy)?;
    let l_door = read_u8_vec(lm_is_doorway)?;
    let l_bgr = read_u8_vec(lm_bgr)?;
    let v_vals = read_f64_vec(visited_xy)?;
    let v_ids = read_i64_vec(visited_ids)?;
    let occ_parsed = match occ_grid {
        Some(obj) if !obj.is_none() => Some(read_occ_grid_view(obj)?),
        _ => None,
    };
    let f_vals = match frontier_xy {
        Some(obj) if !obj.is_none() => read_f64_vec(obj)?,
        _ => Vec::new(),
    };
    let r_vals = match rejected_xy {
        Some(obj) if !obj.is_none() => read_f64_vec(obj)?,
        _ => Vec::new(),
    };
    let (sz, buf) = match occ_parsed {
        Some(ref ov) => {
            let slice = ov.as_slice(py);
            let (oh, ow) = ov.dims();
            render_semantic_topdown_slice(
                rx,
                ry,
                ryaw,
                cx,
                cy,
                eff_range,
                size_px,
                &s_vals,
                &snap_tags,
                &c_vals,
                &cluster_tags,
                &l_vals,
                &l_door,
                &l_bgr,
                &lm_tags,
                &v_vals,
                &v_ids,
                Some((slice, oh, ow, occ_origin_x, occ_origin_y, occ_res_m)),
                &f_vals,
                &r_vals,
            )
        }
        None => render_semantic_topdown_slice(
            rx,
            ry,
            ryaw,
            cx,
            cy,
            eff_range,
            size_px,
            &s_vals,
            &snap_tags,
            &c_vals,
            &cluster_tags,
            &l_vals,
            &l_door,
            &l_bgr,
            &lm_tags,
            &v_vals,
            &v_ids,
            None,
            &f_vals,
            &r_vals,
        ),
    };
    make_u8_array_shape(py, &[sz, sz, 3], &buf)
}

#[allow(clippy::too_many_arguments)]
pub fn select_frontier_snap_matches(
    cand_xy: &[f64],
    snap_xyyaw: &[f64],
    fov_deg: f64,
    max_tiles: usize,
) -> Vec<(usize, usize, f64)> {
    let n_c = cand_xy.len() / 2;
    let n_s = snap_xyyaw.len() / 3;
    if n_c == 0 || n_s == 0 {
        return Vec::new();
    }
    let half_fov_rad = (fov_deg.max(20.0) * 0.48).to_radians();
    let lim = max_tiles.max(1).min(n_c);
    let mut matches = Vec::with_capacity(lim);

    for ci in 0..lim {
        let cx = cand_xy[ci * 2];
        let cy = cand_xy[ci * 2 + 1];
        let mut best_si: Option<usize> = None;
        let mut best_ang = 0.0_f64;
        let mut best_score = -1.0_f64;
        for si in 0..n_s {
            let sx = snap_xyyaw[si * 3];
            let sy = snap_xyyaw[si * 3 + 1];
            let syaw = snap_xyyaw[si * 3 + 2];
            let dx = cx - sx;
            let dy = cy - sy;
            let dist = dx.hypot(dy);
            if !(0.6..=8.5).contains(&dist) {
                continue;
            }
            let diff = dy.atan2(dx) - syaw;
            let ang_err = diff.sin().atan2(diff.cos());
            if ang_err.abs() > half_fov_rad {
                continue;
            }
            let cos_e = ang_err.cos();
            let view_score = (cos_e * cos_e) / (1.0 + 0.25 * (dist - 2.5).abs());
            if view_score > best_score {
                best_score = view_score;
                best_si = Some(si);
                best_ang = ang_err;
            }
        }
        if let Some(si) = best_si {
            matches.push((ci, si, best_ang));
        }
    }
    matches
}

/// Overlay Set-of-Mark candidate badges, normalized pointing ticks, and header onto BGR bytes.
#[allow(clippy::too_many_arguments)]
pub fn annotate_som_core(
    buf: &mut [u8],
    h: usize,
    w: usize,
    in_uv_label_cost: &[(isize, isize, &str, f64)],
    off_screen: &[(f64, &str, f64)], // (rel_bearing_deg, label, route_cost)
    header: &str,
) {
    if h == 0 || w == 0 || buf.len() < h * w * 3 {
        return;
    }
    let mut cv = BgrCanvas { buf, w, h };
    let h_i = h as isize;
    let w_i = w as isize;

    for norm_v in [250_usize, 500, 750] {
        let px = ((norm_v as f64) * 0.001 * (w as f64)).round_ties_even() as isize;
        let py = ((norm_v as f64) * 0.001 * (h as f64)).round_ties_even() as isize;
        cv.draw_line(px, (h_i - 8).max(0), px, h_i - 1, [180, 190, 200], 1);
        cv.draw_line(0, py, 8.min(w_i - 1), py, [180, 190, 200], 1);
        cv.draw_text(px - 10, (h_i - 14).max(0), &norm_v.to_string(), [200, 210, 220]);
    }

    for &(u, v, label, cost) in in_uv_label_cost {
        cv.draw_circle_filled(u, v, 16, [18, 18, 18]);
        cv.draw_circle_filled(u, v, 14, [0, 215, 255]);
        cv.draw_circle_outline(u, v, 16, [255, 255, 255]);
        cv.draw_text(u - 3, v - 2, label, [12, 12, 12]);
        let pill = format!("{cost:.1}m");
        cv.fill_rect(u - 22, v + 17, u + 24, v + 32, [20, 24, 28]);
        cv.draw_text(u - 19, v + 22, &pill, [240, 240, 240]);
    }

    let mut row_l = 0_isize;
    let mut row_r = 0_isize;
    for &(bearing, label, cost) in off_screen {
        if bearing >= 0.0 && row_l < 4 {
            let y = 46 + row_l * 19;
            cv.fill_rect(6, y - 13, 188, y + 4, [20, 24, 30]);
            let txt = format!("<- {label} ({cost:.1}m,{bearing:+.0}deg)");
            cv.draw_text(10, y - 8, &txt, [130, 230, 255]);
            row_l += 1;
        } else if bearing < 0.0 && row_r < 4 {
            let y = 46 + row_r * 19;
            let rx0 = (w_i - 194).max(8);
            cv.fill_rect(rx0, y - 13, w_i - 6, y + 4, [20, 24, 30]);
            let txt = format!("{label} ({cost:.1}m,{bearing:+.0}deg) ->");
            cv.draw_text(rx0 + 4, y - 8, &txt, [130, 230, 255]);
            row_r += 1;
        }
    }

    cv.fill_rect(0, 0, w_i - 1, 27, [18, 22, 26]);
    let hdr: String = header.chars().take(72).collect();
    cv.draw_text(8, 12, &hdr, [240, 244, 248]);
}

#[cfg(feature = "extension-module")]
fn read_bgr_slice_and_copy(bgr_obj: &Bound<'_, PyAny>) -> PyResult<(Vec<u8>, usize, usize)> {
    let shape: Vec<usize> = bgr_obj.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err("image must have shape (H, W, 3)"));
    }
    let (h, w) = (shape[0], shape[1]);
    let py = bgr_obj.py();
    if let Ok(untyped) = PyUntypedBuffer::get(bgr_obj) {
        if untyped.is_c_contiguous() {
            if let Ok(buf) = untyped.into_typed::<u8>() {
                return Ok((buf.to_vec(py)?, h, w));
            }
        }
    }
    let vec = read_u8_vec(bgr_obj)?;
    Ok((vec, h, w))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (bgr, in_uv_label_cost, off_bearing_label_cost, header))]
pub fn annotate_som_bgr(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    in_uv_label_cost: Vec<(isize, isize, String, f64)>,
    off_bearing_label_cost: Vec<(f64, String, f64)>,
    header: &str,
) -> PyResult<Py<PyAny>> {
    let (mut buf, h, w) = read_bgr_slice_and_copy(bgr)?;
    let in_refs: Vec<(isize, isize, &str, f64)> = in_uv_label_cost
        .iter()
        .map(|(u, v, s, c)| (*u, *v, s.as_str(), *c))
        .collect();
    let off_refs: Vec<(f64, &str, f64)> = off_bearing_label_cost
        .iter()
        .map(|(b, s, c)| (*b, s.as_str(), *c))
        .collect();
    annotate_som_core(&mut buf, h, w, &in_refs, &off_refs, header);
    make_u8_array_shape(py, &[h, w, 3], &buf)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (cand_xy, cand_labels, cand_costs, cand_sems, snap_xyyaw, snap_bgrs, snap_notes, fov_deg=79.0, max_tiles=6))]
#[allow(clippy::too_many_arguments)]
pub fn render_frontier_collage(
    py: Python<'_>,
    cand_xy: &Bound<'_, PyAny>,
    cand_labels: Vec<String>,
    cand_costs: Vec<f64>,
    cand_sems: Vec<f64>,
    snap_xyyaw: &Bound<'_, PyAny>,
    snap_bgrs: Vec<Bound<'_, PyAny>>,
    snap_notes: Vec<String>,
    fov_deg: f64,
    max_tiles: usize,
) -> PyResult<Option<Py<PyAny>>> {
    let c_xy = read_f64_vec(cand_xy)?;
    let s_xyyaw = read_f64_vec(snap_xyyaw)?;
    let matched = select_frontier_snap_matches(&c_xy, &s_xyyaw, fov_deg, max_tiles);
    if matched.is_empty() {
        return Ok(None);
    }

    let tw = 240_usize;
    let th = 180_usize;
    let cols = if matched.len() <= 4 { 2 } else { 3 };
    let rows = (matched.len() + cols - 1) / cols;
    let out_w = cols * tw;
    let out_h = rows * th;
    let mut canvas = vec![0_u8; out_h * out_w * 3];
    // Fill blank background color BGR=(22, 24, 28) once for unused grid slots.
    for px in canvas.chunks_exact_mut(3) {
        px[0] = 22;
        px[1] = 24;
        px[2] = 28;
    }

    let tan_half = (fov_deg.max(20.0) * 0.5).to_radians().tan().max(0.1);
    let mut rendered_count = 0usize;
    let mut cached_axes: Option<(usize, usize, BilinearAxis, BilinearAxis)> = None;

    for (tile_idx, &(ci, si, best_ang)) in matched.iter().enumerate() {
        if si >= snap_bgrs.len() {
            continue;
        }
        let img_obj = &snap_bgrs[si];
        let shape: Vec<usize> = img_obj.getattr("shape")?.extract()?;
        if shape.len() != 3 || shape[2] != 3 || shape[0] == 0 || shape[1] == 0 {
            continue;
        }
        let (sh, sw) = (shape[0], shape[1]);
        let r = tile_idx / cols;
        let c = tile_idx % cols;
        let ox = c * tw;
        let oy = r * th;
        let dst_row_stride = out_w * 3;
        let dst_offset = (oy * out_w + ox) * 3;

        let axes_match = matches!(&cached_axes, Some((ch, cw, _, _)) if *ch == sh && *cw == sw);
        if !axes_match {
            cached_axes = Some((sh, sw, build_bilinear_axis(sw, tw), build_bilinear_axis(sh, th)));
        }
        let (_, _, ref ax_x, ref ax_y) = cached_axes.as_ref().expect("just initialized");

        let mut resized = false;
        #[allow(deprecated)]
        if let Ok(untyped) = PyUntypedBuffer::get(img_obj) {
            if untyped.is_c_contiguous() {
                if let Ok(buf) = untyped.into_typed::<u8>() {
                    if let Some(cells) = buf.as_slice(py) {
                        if cells.len() >= sh * sw * 3 {
                            bilinear_resize_bgr_axes(
                                cells,
                                sh,
                                sw,
                                ax_x,
                                ax_y,
                                &mut canvas,
                                th,
                                tw,
                                dst_row_stride,
                                dst_offset,
                            );
                            resized = true;
                        }
                    }
                }
            }
        }
        if !resized {
            let vec = read_u8_vec(img_obj)?;
            bilinear_resize_bgr_axes(
                vec.as_slice(),
                sh,
                sw,
                ax_x,
                ax_y,
                &mut canvas,
                th,
                tw,
                dst_row_stride,
                dst_offset,
            );
        }

        let mut cv = BgrCanvas {
            buf: &mut canvas,
            w: out_w,
            h: out_h,
        };
        let u_rel = (tw as f64) * 0.5 - (tw as f64) * 0.5 * best_ang.tan() / tan_half;
        let u_px = u_rel.clamp(14.0, (tw - 14) as f64) as isize;
        let y_mark = ((th as f64) * 0.56).round_ties_even() as isize;
        let cx_p = (ox as isize) + u_px;
        let cy_p = (oy as isize) + y_mark;
        cv.draw_circle_filled(cx_p, cy_p, 13, [20, 20, 20]);
        cv.draw_circle_filled(cx_p, cy_p, 11, [0, 220, 255]);
        let lbl: String = cand_labels.get(ci).map(|s| s.chars().take(2).collect()).unwrap_or_default();
        cv.draw_text(cx_p - 3, cy_p - 2, &lbl, [12, 12, 12]);

        cv.fill_rect(ox as isize, oy as isize, (ox + tw - 1) as isize, (oy + 23) as isize, [18, 22, 26]);
        let cost = cand_costs.get(ci).copied().unwrap_or(0.0);
        let sem = cand_sems.get(ci).copied().unwrap_or(0.0);
        let hdr: String = format!("{lbl} | {cost:.1}m | sem={sem:.2}").chars().take(28).collect();
        cv.draw_text((ox + 6) as isize, (oy + 10) as isize, &hdr, [235, 240, 246]);

        if let Some(note) = snap_notes.get(si) {
            let trimmed = note.trim();
            if !trimmed.is_empty() {
                cv.fill_rect(
                    ox as isize,
                    (oy + th - 18) as isize,
                    (ox + tw - 1) as isize,
                    (oy + th - 1) as isize,
                    [18, 22, 26],
                );
                let n_txt: String = trimmed.chars().take(30).collect();
                cv.draw_text((ox + 6) as isize, (oy + th - 11) as isize, &n_txt, [180, 220, 240]);
            }
        }
        rendered_count += 1;
    }

    if rendered_count == 0 {
        return Ok(None);
    }
    Ok(Some(make_u8_array_shape(py, &[out_h, out_w, 3], &canvas)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimap_and_semantic_topdown_render_non_empty_bgr() {
        let (sz, buf) = render_minimap_core(
            0.0,
            0.0,
            0.0,
            &[4.0, 1.0, -2.0, -3.0],
            &["A".to_owned(), "B".to_owned()],
            &[0.0, 0.0, 0.0, 8.0, 1.1],
            &[1.0, 0.5],
            &[2.0, -1.0],
            &[-1.0, 1.5],
            320,
            18.0,
        );
        assert_eq!(sz, 320);
        assert_eq!(buf.len(), 320 * 320 * 3);
        let sum: u64 = buf.iter().map(|&v| v as u64).sum();
        assert!(sum > 24 * 320 * 320 * 3);

        let (sz2, buf2) = render_semantic_topdown_core(
            0.0,
            0.0,
            0.2,
            0.0,
            0.0,
            10.0,
            512,
            &[0.0, 0.0, 0.0, 1.5, 0.5, 0.2],
            &["S01".to_owned(), "S02".to_owned()],
            &[3.0, 1.0],
            &["LIVING_ROOM".to_owned()],
            &[3.0, 1.0, 1.0, 0.0],
            &[0, 1],
            &[80, 175, 255, 255, 220, 40],
            &["sofa(3.0,1.0)".to_owned(), "doorway(1.0,0.0)".to_owned()],
            &[0.0, 0.0],
            &[0],
            None,
            &[],
            &[],
        );
        assert_eq!(sz2, 512);
        assert_eq!(buf2.len(), 512 * 512 * 3);

        // Verify 2D occupancy grid compositing places walls (+X=2.0 -> up) and free corridors at expected pixels.
        let mut occ = vec![1_u8; 40 * 40];
        // Grid indices: row=iy (world Y), col=ix (world X). Origin (-4.0, -4.0), res=0.20 -> wx=+2.0 => ix=30, wy=0.0 => iy=20.
        occ[20 * 40 + 30] = 2;
        occ[20 * 40 + 31] = 2;
        let (_, buf_occ) = render_semantic_topdown_core(
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            6.0,
            256,
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            Some((&occ, 40, 40, -4.0, -4.0, 0.20)),
            &[1.0, 1.0],
            &[-1.0, -1.0],
        );
        let wall_cnt = buf_occ
            .chunks_exact(3)
            .filter(|px| *px == [195, 205, 215])
            .count();
        let free_cnt = buf_occ
            .chunks_exact(3)
            .filter(|px| *px == [50, 58, 68])
            .count();
        assert!(wall_cnt >= 4 && free_cnt > 1000);
    }
}
