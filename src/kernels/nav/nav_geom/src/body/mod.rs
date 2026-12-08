//! Deterministic 3D robot body geometry, primitive/AABB SAT collision, sweep bounds,
//! and 3D terrain plane fitting & clearance kernels.
//!
//! Matches C++ `lingtu::nav::collision` (`body.cpp`, `body_io.cpp`, `terrain.cpp`) 100%.

use std::f64::consts::PI;


mod geometry;
mod terrain;
#[cfg(test)]
mod tests;

pub use geometry::*;
pub use terrain::*;

pub const LT_NAV_SHAPE_BOX: i32 = 0;
pub const LT_NAV_SHAPE_SPHERE: i32 = 1;
pub const LT_NAV_SHAPE_CYLINDER: i32 = 2;
pub const LT_NAV_SHAPE_CAPSULE: i32 = 3;

const CONTACT_TOLERANCE_M: f64 = 1e-12;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavVec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavPose {
    pub position: LtNavVec3,
    pub yaw: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavAabb {
    pub center: LtNavVec3,
    pub half_size: LtNavVec3,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavBodyPart {
    pub center: LtNavVec3,
    pub rotation: [f64; 9],
    pub half_size: LtNavVec3,
    pub radius_m: f64,
    pub half_length_m: f64,
    pub shape: i32,
    pub support_contact: u8,
}

impl Default for LtNavBodyPart {
    fn default() -> Self {
        Self {
            center: LtNavVec3::default(),
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3::default(),
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: LT_NAV_SHAPE_BOX,
            support_contact: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavPreparedPart {
    pub center: LtNavVec3,
    pub axes: [LtNavVec3; 3],
    pub half_size: [f64; 3],
    pub radius_m: f64,
    pub bounds: LtNavAabb,
    pub primitive_bounds: LtNavAabb,
    pub unpadded_bounds: LtNavAabb,
    pub horizontal_margin_m: f64,
    pub shape: i32,
    pub support_contact: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavTerrainSurface {
    pub normal: LtNavVec3,
    pub offset_m: f64,
    pub observed_bounds: LtNavAabb,
    pub rms_m: f64,
    pub max_positive_residual_m: f64,
}

impl Default for LtNavTerrainSurface {
    fn default() -> Self {
        Self {
            normal: LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            offset_m: 0.0,
            observed_bounds: LtNavAabb::default(),
            rms_m: 0.0,
            max_positive_residual_m: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct WorldPart {
    center: LtNavVec3,
    axes: [LtNavVec3; 3],
    half_size: [f64; 3],
}

#[inline(always)]
fn add(a: LtNavVec3, b: LtNavVec3) -> LtNavVec3 {
    LtNavVec3 {
        x: a.x + b.x,
        y: a.y + b.y,
        z: a.z + b.z,
    }
}

#[inline(always)]
fn sub(a: LtNavVec3, b: LtNavVec3) -> LtNavVec3 {
    LtNavVec3 {
        x: a.x - b.x,
        y: a.y - b.y,
        z: a.z - b.z,
    }
}

#[inline(always)]
fn scale(v: LtNavVec3, f: f64) -> LtNavVec3 {
    LtNavVec3 {
        x: v.x * f,
        y: v.y * f,
        z: v.z * f,
    }
}

#[inline(always)]
fn dot(a: LtNavVec3, b: LtNavVec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

#[inline(always)]
fn cross(a: LtNavVec3, b: LtNavVec3) -> LtNavVec3 {
    LtNavVec3 {
        x: a.y * b.z - a.z * b.y,
        y: a.z * b.x - a.x * b.z,
        z: a.x * b.y - a.y * b.x,
    }
}

#[inline(always)]
fn yaw_rotate(p: LtNavVec3, cosine: f64, sine: f64) -> LtNavVec3 {
    LtNavVec3 {
        x: cosine * p.x - sine * p.y,
        y: sine * p.x + cosine * p.y,
        z: p.z,
    }
}

#[inline(always)]
fn is_finite_vec3(v: LtNavVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

