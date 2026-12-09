//! Shared `PointCloud2` float32 XYZ/XYZI field layout parsing and little-endian decoding.

use crate::generated::messages::PointCloud2;

pub const POINT_FIELD_FLOAT32: u8 = 7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CloudXyzLayout {
    pub ox: usize,
    pub oy: usize,
    pub oz: usize,
    pub oi: Option<usize>,
    pub step: usize,
    pub count: usize,
}

impl PointCloud2 {
    /// Parse little-endian float32 XYZ (and optional intensity) field offsets, stride,
    /// and safe point count bounded by `self.data.len()`.
    ///
    /// When `allow_empty_fields` is true and `self.fields` is empty, defaults to packed
    /// `(0, 4, 8)` offsets. When `strict_types` is true, requires `datatype == 7 (FLOAT32)`
    /// and `count == 1`.
    pub fn xyz_layout(&self, allow_empty_fields: bool, strict_types: bool) -> Option<CloudXyzLayout> {
        if self.is_bigendian || self.data.is_empty() || self.point_step < 12 {
            return None;
        }
        let step = self.point_step as usize;
        let (ox, oy, oz, oi) = if self.fields.is_empty() {
            if !allow_empty_fields {
                return None;
            }
            (0usize, 4usize, 8usize, None)
        } else {
            let (mut ox, mut oy, mut oz, mut oi) = (None, None, None, None);
            for f in &self.fields {
                if strict_types {
                    if f.datatype != POINT_FIELD_FLOAT32 || f.count != 1 {
                        continue;
                    }
                } else if (f.datatype != 0 && f.datatype != POINT_FIELD_FLOAT32) || f.count > 1 {
                    continue;
                }
                match f.name.as_str() {
                    "x" => ox = Some(f.offset as usize),
                    "y" => oy = Some(f.offset as usize),
                    "z" => oz = Some(f.offset as usize),
                    "intensity" | "i" => oi = Some(f.offset as usize),
                    _ => {}
                }
            }
            (ox?, oy?, oz?, oi.filter(|&o| o + 4 <= step))
        };
        if ox + 4 > step || oy + 4 > step || oz + 4 > step {
            return None;
        }
        let avail = self.data.len() / step;
        let declared = (self.width as usize).saturating_mul((self.height as usize).max(1));
        let count = if declared > 0 { declared.min(avail) } else { avail };
        Some(CloudXyzLayout {
            ox,
            oy,
            oz,
            oi,
            step,
            count,
        })
    }

    #[inline(always)]
    pub fn read_f32_le(&self, offset: usize) -> f32 {
        f32::from_le_bytes([
            self.data[offset],
            self.data[offset + 1],
            self.data[offset + 2],
            self.data[offset + 3],
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::generated::messages::PointField;

    #[test]
    fn parses_packed_and_strided_float32_clouds() {
        let mut cloud = PointCloud2 {
            width: 3,
            height: 1,
            point_step: 16,
            data: vec![0u8; 48],
            fields: vec![
                PointField { name: "x".into(), offset: 0, datatype: POINT_FIELD_FLOAT32, count: 1 },
                PointField { name: "y".into(), offset: 4, datatype: POINT_FIELD_FLOAT32, count: 1 },
                PointField { name: "z".into(), offset: 8, datatype: POINT_FIELD_FLOAT32, count: 1 },
                PointField { name: "intensity".into(), offset: 12, datatype: POINT_FIELD_FLOAT32, count: 1 },
            ],
            ..Default::default()
        };
        let layout = cloud.xyz_layout(false, true).expect("valid layout");
        assert_eq!(layout.ox, 0);
        assert_eq!(layout.oy, 4);
        assert_eq!(layout.oz, 8);
        assert_eq!(layout.oi, Some(12));
        assert_eq!(layout.step, 16);
        assert_eq!(layout.count, 3);

        cloud.is_bigendian = true;
        assert!(cloud.xyz_layout(false, true).is_none());

        cloud.is_bigendian = false;
        cloud.fields.clear();
        assert!(cloud.xyz_layout(false, true).is_none());
        let fallback = cloud.xyz_layout(true, true).expect("empty fallback");
        assert_eq!((fallback.ox, fallback.oy, fallback.oz), (0, 4, 8));
    }
}
