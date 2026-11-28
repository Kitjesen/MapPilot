//! Deterministic 3D robot body geometry, primitive/AABB SAT collision, sweep bounds,
//! and 3D terrain plane fitting & clearance kernels.
//!
//! Matches C++ `lingtu::nav::collision` (`body.cpp`, `body_io.cpp`, `terrain.cpp`) 100%.

use std::cmp::Ordering;
use std::f64::consts::PI;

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

#[inline(always)]
fn padded_half_size(part: &LtNavBodyPart, margin: f64) -> [f64; 3] {
    if part.shape == LT_NAV_SHAPE_SPHERE {
        let r = part.radius_m + margin;
        return [r, r, r];
    }
    if part.shape == LT_NAV_SHAPE_CYLINDER || part.shape == LT_NAV_SHAPE_CAPSULE {
        let cap = if part.shape == LT_NAV_SHAPE_CAPSULE {
            part.radius_m
        } else {
            0.0
        };
        return [
            part.radius_m + margin,
            part.radius_m + margin,
            part.half_length_m + margin + cap,
        ];
    }
    [
        part.half_size.x + margin,
        part.half_size.y + margin,
        part.half_size.z + margin,
    ]
}

fn transform_part(part: &LtNavBodyPart, pose: &LtNavPose, margin: f64) -> WorldPart {
    let cosine = pose.yaw.cos();
    let sine = pose.yaw.sin();
    let center = add(pose.position, yaw_rotate(part.center, cosine, sine));
    let mut axes = [LtNavVec3::default(); 3];
    for axis in 0..3 {
        axes[axis] = yaw_rotate(
            LtNavVec3 {
                x: part.rotation[axis],
                y: part.rotation[3 + axis],
                z: part.rotation[6 + axis],
            },
            cosine,
            sine,
        );
    }
    let half_size = padded_half_size(part, margin);
    if part.shape == LT_NAV_SHAPE_SPHERE {
        axes = [
            LtNavVec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            LtNavVec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        ];
    } else if part.shape == LT_NAV_SHAPE_CYLINDER || part.shape == LT_NAV_SHAPE_CAPSULE {
        let axis = axes[2];
        let mut radial = cross(
            axis,
            cross(
                LtNavVec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
                axis,
            ),
        );
        let radial_norm = dot(radial, radial).sqrt();
        if radial_norm > 1e-12 {
            radial = scale(radial, 1.0 / radial_norm);
        } else {
            radial = cross(
                LtNavVec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                },
                axis,
            );
            radial = scale(radial, 1.0 / dot(radial, radial).sqrt());
        }
        axes = [radial, cross(axis, radial), axis];
    }
    WorldPart {
        center,
        axes,
        half_size,
    }
}

#[inline]
fn world_bounds(part: &WorldPart) -> LtNavAabb {
    let mut extent = LtNavVec3::default();
    for i in 0..3 {
        extent.x += part.axes[i].x.abs() * part.half_size[i];
        extent.y += part.axes[i].y.abs() * part.half_size[i];
        extent.z += part.axes[i].z.abs() * part.half_size[i];
    }
    LtNavAabb {
        center: part.center,
        half_size: extent,
    }
}

#[inline(always)]
fn horizontal_expansion(mut box_aabb: LtNavAabb, margin: f64) -> LtNavAabb {
    box_aabb.half_size.x += margin;
    box_aabb.half_size.y += margin;
    box_aabb
}

#[inline]
fn source_bounds(part: &LtNavBodyPart, world: &WorldPart) -> LtNavAabb {
    if part.shape == LT_NAV_SHAPE_BOX {
        return world_bounds(world);
    }
    if part.shape == LT_NAV_SHAPE_SPHERE {
        return LtNavAabb {
            center: world.center,
            half_size: LtNavVec3 {
                x: part.radius_m,
                y: part.radius_m,
                z: part.radius_m,
            },
        };
    }
    let axis = world.axes[2];
    let extent = |component: f64, perp_norm: f64| -> f64 {
        let radial = if part.shape == LT_NAV_SHAPE_CAPSULE {
            part.radius_m
        } else {
            part.radius_m * perp_norm
        };
        component.abs() * part.half_length_m + radial
    };
    LtNavAabb {
        center: world.center,
        half_size: LtNavVec3 {
            x: extent(axis.x, axis.y.hypot(axis.z)),
            y: extent(axis.y, axis.x.hypot(axis.z)),
            z: extent(axis.z, axis.x.hypot(axis.y)),
        },
    }
}

#[inline(always)]
fn separates<const UNIT_AXIS: bool>(
    axes: &[LtNavVec3; 3],
    half_size: &[f64; 3],
    box_aabb: &LtNavAabb,
    difference: LtNavVec3,
    axis: LtNavVec3,
    shape: i32,
    primitive_radius: f64,
) -> bool {
    let norm = if UNIT_AXIS {
        1.0
    } else {
        let sq = dot(axis, axis);
        if sq <= 1e-30 {
            return false;
        }
        sq.sqrt()
    };
    let mut radius = axis.x.abs() * box_aabb.half_size.x
        + axis.y.abs() * box_aabb.half_size.y
        + axis.z.abs() * box_aabb.half_size.z;
    if shape == LT_NAV_SHAPE_CYLINDER {
        let perp = cross(axis, axes[2]);
        radius += half_size[2] * dot(axis, axes[2]).abs()
            + primitive_radius * dot(perp, perp).sqrt();
    } else {
        for i in 0..3 {
            radius += half_size[i] * dot(axis, axes[i]).abs();
        }
    }
    dot(difference, axis).abs() > radius + CONTACT_TOLERANCE_M * norm
}

fn geometry_intersects(
    center: LtNavVec3,
    axes: &[LtNavVec3; 3],
    half_size: &[f64; 3],
    shape: i32,
    sphere_radius: f64,
    box_aabb: &LtNavAabb,
) -> bool {
    if shape == LT_NAV_SHAPE_SPHERE {
        let offset = sub(center, box_aabb.center);
        let x = (offset.x.abs() - box_aabb.half_size.x).max(0.0);
        let y = (offset.y.abs() - box_aabb.half_size.y).max(0.0);
        let z = (offset.z.abs() - box_aabb.half_size.z).max(0.0);
        let radius = sphere_radius + CONTACT_TOLERANCE_M;
        return x * x + y * y + z * z <= radius * radius;
    }
    let difference = sub(box_aabb.center, center);
    const BOX_AXES: [LtNavVec3; 3] = [
        LtNavVec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
        LtNavVec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        },
        LtNavVec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
    ];
    for &axis in axes {
        if separates::<true>(axes, half_size, box_aabb, difference, axis, shape, sphere_radius) {
            return false;
        }
    }
    for &axis in &BOX_AXES {
        if separates::<true>(axes, half_size, box_aabb, difference, axis, shape, sphere_radius) {
            return false;
        }
    }
    for &part_axis in axes {
        for &box_axis in &BOX_AXES {
            if separates::<false>(
                axes,
                half_size,
                box_aabb,
                difference,
                cross(part_axis, box_axis),
                shape,
                sphere_radius,
            ) {
                return false;
            }
        }
    }
    if shape == LT_NAV_SHAPE_CYLINDER {
        let nearest = LtNavVec3 {
            x: center
                .x
                .clamp(
                    box_aabb.center.x - box_aabb.half_size.x,
                    box_aabb.center.x + box_aabb.half_size.x,
                )
                - center.x,
            y: center
                .y
                .clamp(
                    box_aabb.center.y - box_aabb.half_size.y,
                    box_aabb.center.y + box_aabb.half_size.y,
                )
                - center.y,
            z: center
                .z
                .clamp(
                    box_aabb.center.z - box_aabb.half_size.z,
                    box_aabb.center.z + box_aabb.half_size.z,
                )
                - center.z,
        };
        for candidate in [difference, nearest] {
            let radial = sub(candidate, scale(axes[2], dot(candidate, axes[2])));
            if separates::<false>(axes, half_size, box_aabb, difference, radial, shape, sphere_radius)
            {
                return false;
            }
        }
    }
    true
}

pub fn prepare_part(
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    margin: f64,
    horizontal_margin: f64,
) -> LtNavPreparedPart {
    let world = transform_part(part, pose, margin);
    let mut unpadded = world;
    unpadded.half_size = padded_half_size(part, 0.0);
    LtNavPreparedPart {
        center: world.center,
        axes: world.axes,
        half_size: world.half_size,
        radius_m: part.radius_m + margin,
        bounds: horizontal_expansion(world_bounds(&world), horizontal_margin),
        primitive_bounds: source_bounds(part, &unpadded),
        unpadded_bounds: world_bounds(&unpadded),
        horizontal_margin_m: horizontal_margin,
        shape: part.shape,
        support_contact: part.support_contact,
    }
}

pub fn part_bounds(
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    margin: f64,
    horizontal_margin: f64,
) -> LtNavAabb {
    horizontal_expansion(
        world_bounds(&transform_part(part, pose, margin)),
        horizontal_margin,
    )
}

pub fn primitive_bounds(part: &LtNavBodyPart, pose: &LtNavPose) -> LtNavAabb {
    let world = transform_part(part, pose, 0.0);
    source_bounds(part, &world)
}

pub fn primitive_lowest_z(part: &LtNavBodyPart, pose: &LtNavPose) -> f64 {
    let b = primitive_bounds(part, pose);
    b.center.z - b.half_size.z
}

#[inline]
pub fn allows_ground_contact(part: &LtNavPreparedPart, occupied: &LtNavAabb) -> bool {
    part.support_contact != 0
        && occupied.center.z + occupied.half_size.z
            <= part.primitive_bounds.center.z - part.primitive_bounds.half_size.z
                + CONTACT_TOLERANCE_M
}

pub fn body_bounds(
    parts: &[LtNavBodyPart],
    margin_m: f64,
    horizontal_margin_m: f64,
    pose: &LtNavPose,
) -> LtNavAabb {
    if parts.is_empty() {
        return LtNavAabb {
            center: pose.position,
            half_size: LtNavVec3::default(),
        };
    }
    let mut low = LtNavVec3 {
        x: f64::INFINITY,
        y: f64::INFINITY,
        z: f64::INFINITY,
    };
    let mut high = LtNavVec3 {
        x: f64::NEG_INFINITY,
        y: f64::NEG_INFINITY,
        z: f64::NEG_INFINITY,
    };
    for part in parts {
        let b = part_bounds(part, pose, margin_m, horizontal_margin_m);
        low.x = low.x.min(b.center.x - b.half_size.x);
        low.y = low.y.min(b.center.y - b.half_size.y);
        low.z = low.z.min(b.center.z - b.half_size.z);
        high.x = high.x.max(b.center.x + b.half_size.x);
        high.y = high.y.max(b.center.y + b.half_size.y);
        high.z = high.z.max(b.center.z + b.half_size.z);
    }
    LtNavAabb {
        center: scale(add(low, high), 0.5),
        half_size: scale(sub(high, low), 0.5),
    }
}

pub fn intersects_part(
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    box_aabb: &LtNavAabb,
    margin: f64,
    horizontal_margin: f64,
) -> bool {
    let world = transform_part(part, pose, margin);
    let expanded = horizontal_expansion(*box_aabb, horizontal_margin);
    geometry_intersects(
        world.center,
        &world.axes,
        &world.half_size,
        part.shape,
        part.radius_m + margin,
        &expanded,
    )
}

#[inline]
pub fn intersects_prepared(part: &LtNavPreparedPart, box_aabb: &LtNavAabb) -> bool {
    let expanded = horizontal_expansion(*box_aabb, part.horizontal_margin_m);
    geometry_intersects(
        part.center,
        &part.axes,
        &part.half_size,
        part.shape,
        part.radius_m,
        &expanded,
    )
}

#[inline]
pub fn shortest_yaw_delta(from: f64, to: f64) -> f64 {
    let x = to - from;
    let y = 2.0 * PI;
    let q = (x / y).round_ties_even();
    x - q * y
}

pub fn sweep_radius(parts: &[LtNavBodyPart], margin_m: f64, horizontal_margin_m: f64) -> f64 {
    let mut radius = 0.0_f64;
    let body_frame = LtNavPose::default();
    for part in parts {
        let world = transform_part(part, &body_frame, margin_m);
        for &sx in &[-1.0_f64, 1.0_f64] {
            for &sy in &[-1.0_f64, 1.0_f64] {
                for &sz in &[-1.0_f64, 1.0_f64] {
                    let c0 = add(world.center, scale(world.axes[0], sx * world.half_size[0]));
                    let c1 = add(c0, scale(world.axes[1], sy * world.half_size[1]));
                    let corner = add(c1, scale(world.axes[2], sz * world.half_size[2]));
                    radius = radius.max(corner.x.hypot(corner.y));
                }
            }
        }
    }
    radius + std::f64::consts::SQRT_2 * horizontal_margin_m
}

#[inline]
pub fn sweep_bound(radius: f64, from: &LtNavPose, to: &LtNavPose) -> f64 {
    let tr = sub(to.position, from.position);
    dot(tr, tr).sqrt() + radius * shortest_yaw_delta(from.yaw, to.yaw).abs()
}

/// Validates a loaded body part.
/// Returns: 0 = ok, 1 = nonfinite, 2 = invalid geometry, 3 = rotation not orthonormal, 4 = invalid shape.
pub fn validate_part(part: &LtNavBodyPart) -> i32 {
    if part.shape < LT_NAV_SHAPE_BOX || part.shape > LT_NAV_SHAPE_CAPSULE {
        return 4;
    }
    let scalars = [
        part.center.x,
        part.center.y,
        part.center.z,
        part.half_size.x,
        part.half_size.y,
        part.half_size.z,
        part.radius_m,
        part.half_length_m,
    ];
    if !scalars.iter().all(|v| v.is_finite()) {
        return 1;
    }
    if part.half_size.x <= 0.0
        || part.half_size.y <= 0.0
        || part.half_size.z <= 0.0
        || part.radius_m < 0.0
        || part.half_length_m < 0.0
        || (part.shape != LT_NAV_SHAPE_BOX && part.radius_m <= 0.0)
    {
        return 2;
    }
    for row in 0..3 {
        for col in 0..3 {
            let mut val = 0.0_f64;
            for k in 0..3 {
                val += part.rotation[3 * row + k] * part.rotation[3 * col + k];
            }
            let target = if row == col { 1.0 } else { 0.0 };
            if !val.is_finite() || (val - target).abs() > 1e-6 {
                return 3;
            }
        }
    }
    0
}

pub fn primitive_plane_clearance(
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    surface: &LtNavTerrainSurface,
    margin: f64,
) -> f64 {
    let cosine = pose.yaw.cos();
    let sine = pose.yaw.sin();
    let center = LtNavVec3 {
        x: pose.position.x + cosine * part.center.x - sine * part.center.y,
        y: pose.position.y + sine * part.center.x + cosine * part.center.y,
        z: pose.position.z + part.center.z,
    };
    let local_normal = LtNavVec3 {
        x: cosine * surface.normal.x + sine * surface.normal.y,
        y: -sine * surface.normal.x + cosine * surface.normal.y,
        z: surface.normal.z,
    };
    let q = LtNavVec3 {
        x: part.rotation[0] * local_normal.x
            + part.rotation[3] * local_normal.y
            + part.rotation[6] * local_normal.z,
        y: part.rotation[1] * local_normal.x
            + part.rotation[4] * local_normal.y
            + part.rotation[7] * local_normal.z,
        z: part.rotation[2] * local_normal.x
            + part.rotation[5] * local_normal.y
            + part.rotation[8] * local_normal.z,
    };
    let radius = if part.shape == LT_NAV_SHAPE_BOX {
        q.x.abs() * (part.half_size.x + margin)
            + q.y.abs() * (part.half_size.y + margin)
            + q.z.abs() * (part.half_size.z + margin)
    } else if part.shape == LT_NAV_SHAPE_SPHERE {
        part.radius_m + margin
    } else if part.shape == LT_NAV_SHAPE_CYLINDER {
        (part.half_length_m + margin) * q.z.abs() + (part.radius_m + margin) * q.x.hypot(q.y)
    } else {
        part.half_length_m * q.z.abs() + part.radius_m + margin
    };
    dot(surface.normal, center) + surface.offset_m - radius
}

#[inline]
pub fn terrain_surface_height_at(surface: &LtNavTerrainSurface, x: f64, y: f64) -> f64 {
    -(surface.normal.x * x + surface.normal.y * y + surface.offset_m) / surface.normal.z
}

#[inline]
pub fn nominal_ground_height(parts: &[LtNavBodyPart], pose: &LtNavPose) -> f64 {
    let mut height = pose.position.z;
    let mut found = false;
    for part in parts {
        if part.support_contact != 0 {
            let bottom = primitive_lowest_z(part, pose);
            if !found || bottom < height {
                height = bottom;
            }
            found = true;
        }
    }
    height
}

#[inline]
pub fn part_terrain_surface(
    terrain: &NavTerrain,
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    ground_height: f64,
    resolution: f64,
    margin: f64,
    horizontal_margin: f64,
) -> Option<LtNavTerrainSurface> {
    let primitive = primitive_bounds(part, pose);
    let collision_bounds = part_bounds(part, pose, margin, horizontal_margin);
    let expected = if part.support_contact != 0 {
        primitive_lowest_z(part, pose)
    } else {
        ground_height
    };
    let radius = (2.0 * resolution)
        .max(collision_bounds.half_size.x.hypot(collision_bounds.half_size.y) + resolution);
    terrain.fit_surface(
        LtNavVec3 {
            x: primitive.center.x,
            y: primitive.center.y,
            z: expected,
        },
        resolution + 0.03,
        radius,
        false,
    )
}

#[inline]
pub fn terrain_cell_clear(
    terrain: &NavTerrain,
    part: &LtNavBodyPart,
    pose: &LtNavPose,
    margin: f64,
    cell: &LtNavAabb,
    surface: &LtNavTerrainSurface,
    horizontal_margin: f64,
) -> bool {
    let Some(rise) = terrain.explains(cell, surface) else {
        return false;
    };
    if part.support_contact != 0
        && primitive_plane_clearance(part, pose, surface, 0.0) - rise >= -1e-12
    {
        return true;
    }
    primitive_plane_clearance(part, pose, surface, margin)
        - rise
        - horizontal_margin * (surface.normal.x.abs() + surface.normal.y.abs())
        > 1e-12
}

// ============================================================================
// 3D Terrain Spatial Index & Local Planar Surface Fitting
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct TerrainCell {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug)]
struct TerrainBucket {
    key: TerrainCell,
    begin: u32,
    end: u32,
}

#[derive(Clone, Copy, Debug)]
struct SamplePoint {
    cx: i32,
    cy: i32,
    cz: i32,
    seq: u32,
    point: LtNavVec3,
}

#[derive(Clone, Copy, Debug)]
struct FitColumn {
    begin: u32,
    end: u32,
    nearest_z: f64,
    mean: LtNavVec3,
}

#[inline]
fn for_each_corner<F: FnMut(LtNavVec3)>(box_aabb: &LtNavAabb, mut cb: F) {
    let low = [
        box_aabb.center.x - box_aabb.half_size.x,
        box_aabb.center.y - box_aabb.half_size.y,
        box_aabb.center.z - box_aabb.half_size.z,
    ];
    let high = [
        box_aabb.center.x + box_aabb.half_size.x,
        box_aabb.center.y + box_aabb.half_size.y,
        box_aabb.center.z + box_aabb.half_size.z,
    ];
    let nx = if low[0] == high[0] { 1 } else { 2 };
    let ny = if low[1] == high[1] { 1 } else { 2 };
    let nz = if low[2] == high[2] { 1 } else { 2 };
    for ix in 0..nx {
        let px = if ix != 0 { high[0] } else { low[0] };
        for iy in 0..ny {
            let py = if iy != 0 { high[1] } else { low[1] };
            for iz in 0..nz {
                let pz = if iz != 0 { high[2] } else { low[2] };
                cb(LtNavVec3 {
                    x: px,
                    y: py,
                    z: pz,
                });
            }
        }
    }
}

fn fit_columns(
    samples: &[SamplePoint],
    runs: &[(u32, u32)],
    origin: LtNavVec3,
    seed_z: f64,
    resolution: f64,
    tolerance: f64,
) -> Option<LtNavTerrainSurface> {
    if runs.len() < 3 {
        return None;
    }
    let mut columns: Vec<FitColumn> = Vec::with_capacity(runs.len());
    let half_res = resolution * 0.5;
    let mut mean = LtNavVec3::default();
    for &(begin, end) in runs {
        let mut nearest_z = samples[begin as usize].point.z;
        let mut best_dz = (nearest_z - seed_z).abs();
        for s in &samples[(begin as usize + 1)..(end as usize)] {
            let dz = (s.point.z - seed_z).abs();
            if dz < best_dz {
                best_dz = dz;
                nearest_z = s.point.z;
            }
        }
        let mut col_mean = LtNavVec3::default();
        let mut layer_count = 0u32;
        for s in &samples[(begin as usize)..(end as usize)] {
            let p = s.point;
            if (p.z - nearest_z).abs() > half_res {
                continue;
            }
            col_mean.x += p.x - origin.x;
            col_mean.y += p.y - origin.y;
            col_mean.z += p.z - origin.z;
            layer_count += 1;
        }
        let inv_n = 1.0 / (layer_count as f64);
        col_mean.x *= inv_n;
        col_mean.y *= inv_n;
        col_mean.z *= inv_n;
        mean.x += col_mean.x;
        mean.y += col_mean.y;
        mean.z += col_mean.z;
        columns.push(FitColumn {
            begin,
            end,
            nearest_z,
            mean: col_mean,
        });
    }
    let count = columns.len() as f64;
    mean.x /= count;
    mean.y /= count;
    mean.z /= count;
    let mut xx = 0.0_f64;
    let mut yy = 0.0_f64;
    let mut xy = 0.0_f64;
    let mut xz = 0.0_f64;
    let mut yz = 0.0_f64;
    for col in &columns {
        let x = col.mean.x - mean.x;
        let y = col.mean.y - mean.y;
        let z = col.mean.z - mean.z;
        xx += x * x;
        yy += y * y;
        xy += x * y;
        xz += x * z;
        yz += y * z;
    }
    let det = xx * yy - xy * xy;
    if xx + yy <= 0.0 || det <= 1e-10 * (xx + yy) * (xx + yy) {
        return None;
    }
    let a = (xz * yy - yz * xy) / det;
    let b = (yz * xx - xz * xy) / det;
    let intercept = mean.z - a * mean.x - b * mean.y;
    let norm = a.hypot(b).hypot(1.0);
    let inv_norm = 1.0 / norm;
    let max_residual = 2.0 * tolerance;
    let mut squared_residual = 0.0_f64;
    let mut max_positive_residual = 0.0_f64;
    let mut low = LtNavVec3 {
        x: f64::INFINITY,
        y: f64::INFINITY,
        z: f64::INFINITY,
    };
    let mut high = LtNavVec3 {
        x: f64::NEG_INFINITY,
        y: f64::NEG_INFINITY,
        z: f64::NEG_INFINITY,
    };
    for col in &columns {
        let mut column_residual = 0.0_f64;
        let mut layer_count = 0u32;
        for s in &samples[(col.begin as usize)..(col.end as usize)] {
            let w = s.point;
            if (w.z - col.nearest_z).abs() > half_res {
                continue;
            }
            let px = w.x - origin.x;
            let py = w.y - origin.y;
            let pz = w.z - origin.z;
            let residual = (pz - a * px - b * py - intercept) * inv_norm;
            if residual.abs() > max_residual {
                return None;
            }
            max_positive_residual = max_positive_residual.max(residual);
            column_residual += residual * residual;
            layer_count += 1;
            low.x = low.x.min(w.x);
            high.x = high.x.max(w.x);
            low.y = low.y.min(w.y);
            high.y = high.y.max(w.y);
            low.z = low.z.min(w.z);
            high.z = high.z.max(w.z);
        }
        squared_residual += column_residual / (layer_count as f64);
    }
    let rms = (squared_residual / count).sqrt();
    if rms > tolerance {
        return None;
    }
    Some(LtNavTerrainSurface {
        normal: LtNavVec3 {
            x: -a * inv_norm,
            y: -b * inv_norm,
            z: inv_norm,
        },
        offset_m: (a * origin.x + b * origin.y - origin.z - intercept) * inv_norm,
        observed_bounds: LtNavAabb {
            center: LtNavVec3 {
                x: (low.x + high.x) * 0.5,
                y: (low.y + high.y) * 0.5,
                z: (low.z + high.z) * 0.5,
            },
            half_size: LtNavVec3 {
                x: (high.x - low.x + resolution) * 0.5,
                y: (high.y - low.y + resolution) * 0.5,
                z: (high.z - low.z) * 0.5,
            },
        },
        rms_m: rms,
        max_positive_residual_m: max_positive_residual,
    })
}

pub struct NavTerrain {
    resolution_m: f64,
    bounded_hits: bool,
    samples: Vec<LtNavAabb>,
    cell_buckets: Vec<TerrainBucket>,
    cell_indices: Vec<u32>,
    hit_buckets: Vec<TerrainBucket>,
    hit_indices: Vec<u32>,
}

impl NavTerrain {
    #[inline]
    fn cell(&self, p: LtNavVec3) -> TerrainCell {
        let br = 5.0 * self.resolution_m;
        TerrainCell {
            x: (p.x / br).floor() as i32,
            y: (p.y / br).floor() as i32,
            z: (p.z / br).floor() as i32,
        }
    }

    #[inline]
    fn hit_cell(&self, p: LtNavVec3) -> TerrainCell {
        let r = self.resolution_m;
        TerrainCell {
            x: (p.x / r).floor() as i32,
            y: (p.y / r).floor() as i32,
            z: (p.z / r).floor() as i32,
        }
    }

    fn build_bucket_index<F: Fn(LtNavVec3) -> TerrainCell>(
        samples: &[LtNavAabb],
        key_fn: F,
    ) -> (Vec<TerrainBucket>, Vec<u32>) {
        let n = samples.len();
        if n == 0 {
            return (Vec::new(), Vec::new());
        }
        let mut cells: Vec<TerrainCell> = Vec::with_capacity(n);
        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        let mut min_z = i32::MAX;
        let mut max_z = i32::MIN;
        for s in samples {
            let c = key_fn(s.center);
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
            min_z = min_z.min(c.z);
            max_z = max_z.max(c.z);
            cells.push(c);
        }

        let span_x = i64::from(max_x) - i64::from(min_x);
        let span_y = i64::from(max_y) - i64::from(min_y);
        let span_z = i64::from(max_z) - i64::from(min_z);
        if span_x < 1024 && span_y < 1024 && span_z < 1024 {
            // Stable 3-pass 10-bit LSD radix sort: O(N) linear time preserving
            // exact (x, y, z, sample_index) ordering for local windows <= 51 m.
            let mut src: Vec<(u32, u32)> = cells
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let rx = (c.x - min_x) as u32;
                    let ry = (c.y - min_y) as u32;
                    let rz = (c.z - min_z) as u32;
                    ((rx << 20) | (ry << 10) | rz, i as u32)
                })
                .collect();
            let mut dst = vec![(0u32, 0u32); n];
            let mut counts = [0u32; 1024];
            let passes = [
                (span_z as usize, 0u32),
                (span_y as usize, 10u32),
                (span_x as usize, 20u32),
            ];
            for (span, shift) in passes {
                if span == 0 {
                    continue;
                }
                let bins = span + 1;
                counts[..bins].fill(0);
                for &(k, _) in &src {
                    counts[((k >> shift) & 0x3FF) as usize] += 1;
                }
                let mut sum = 0u32;
                for c in &mut counts[..bins] {
                    let v = *c;
                    *c = sum;
                    sum += v;
                }
                for &item in &src {
                    let b = ((item.0 >> shift) & 0x3FF) as usize;
                    let pos = counts[b] as usize;
                    counts[b] = (pos + 1) as u32;
                    dst[pos] = item;
                }
                std::mem::swap(&mut src, &mut dst);
            }
            let mut indices = Vec::with_capacity(n);
            let mut buckets = Vec::with_capacity(n / 4 + 1);
            let mut begin = 0usize;
            while begin < n {
                let packed = src[begin].0;
                let mut end = begin;
                while end < n && src[end].0 == packed {
                    indices.push(src[end].1);
                    end += 1;
                }
                let key = TerrainCell {
                    x: min_x + ((packed >> 20) as i32),
                    y: min_y + (((packed >> 10) & 0x3FF) as i32),
                    z: min_z + ((packed & 0x3FF) as i32),
                };
                buckets.push(TerrainBucket {
                    key,
                    begin: begin as u32,
                    end: end as u32,
                });
                begin = end;
            }
            return (buckets, indices);
        }

        let mut entries: Vec<(TerrainCell, u32)> = cells
            .into_iter()
            .enumerate()
            .map(|(i, c)| (c, i as u32))
            .collect();
        entries.sort_unstable_by(|a, b| match a.0.cmp(&b.0) {
            Ordering::Equal => a.1.cmp(&b.1),
            ord => ord,
        });
        let mut indices = vec![0u32; n];
        let mut buckets = Vec::with_capacity(n / 4 + 1);
        let mut begin = 0usize;
        while begin < n {
            let key = entries[begin].0;
            let mut end = begin;
            while end < n && entries[end].0 == key {
                indices[end] = entries[end].1;
                end += 1;
            }
            buckets.push(TerrainBucket {
                key,
                begin: begin as u32,
                end: end as u32,
            });
            begin = end;
        }
        (buckets, indices)
    }

    pub fn from_owned_hit_bounds(
        samples: Vec<LtNavAabb>,
        sample_resolution_m: f64,
    ) -> Option<Self> {
        if !sample_resolution_m.is_finite() || sample_resolution_m <= 0.0 {
            return None;
        }
        Some(Self::finalize(samples, sample_resolution_m, true))
    }

    fn finalize(samples: Vec<LtNavAabb>, resolution_m: f64, bounded_hits: bool) -> Self {
        let mut terrain = Self {
            resolution_m,
            bounded_hits,
            samples,
            cell_buckets: Vec::new(),
            cell_indices: Vec::new(),
            hit_buckets: Vec::new(),
            hit_indices: Vec::new(),
        };
        if !terrain.samples.is_empty() {
            let (cb, ci) = Self::build_bucket_index(&terrain.samples, |p| terrain.cell(p));
            terrain.cell_buckets = cb;
            terrain.cell_indices = ci;
            if bounded_hits {
                let (hb, hi) = Self::build_bucket_index(&terrain.samples, |p| terrain.hit_cell(p));
                terrain.hit_buckets = hb;
                terrain.hit_indices = hi;
            }
        }
        terrain
    }

    pub fn from_points(points: &[LtNavVec3], sample_resolution_m: f64) -> Option<Self> {
        if !sample_resolution_m.is_finite() || sample_resolution_m <= 0.0 {
            return None;
        }
        let mut samples = Vec::with_capacity(points.len());
        for &p in points {
            if !is_finite_vec3(p) {
                continue;
            }
            samples.push(LtNavAabb {
                center: p,
                half_size: LtNavVec3::default(),
            });
        }
        Some(Self::finalize(samples, sample_resolution_m, false))
    }

    pub fn from_hit_bounds(boxes: &[LtNavAabb], sample_resolution_m: f64) -> Option<Self> {
        if !sample_resolution_m.is_finite() || sample_resolution_m <= 0.0 {
            return None;
        }
        let mut samples = Vec::with_capacity(boxes.len());
        for &b in boxes {
            if !is_finite_vec3(b.center)
                || !is_finite_vec3(b.half_size)
                || b.half_size.x < 0.0
                || b.half_size.y < 0.0
                || b.half_size.z < 0.0
            {
                continue;
            }
            samples.push(b);
        }
        Some(Self::finalize(samples, sample_resolution_m, true))
    }

    #[inline]
    pub fn resolution(&self) -> f64 {
        self.resolution_m
    }

    pub fn hit_bounds_clear(&self, part: &LtNavPreparedPart, occupied: &LtNavAabb) -> bool {
        if !self.bounded_hits || self.hit_buckets.is_empty() {
            return false;
        }
        let key = self.hit_cell(occupied.center);
        let idx = self.hit_buckets.partition_point(|b| b.key < key);
        if idx >= self.hit_buckets.len() || self.hit_buckets[idx].key != key {
            return false;
        }
        let bucket = self.hit_buckets[idx];
        let min_x = occupied.center.x - occupied.half_size.x;
        let min_y = occupied.center.y - occupied.half_size.y;
        let min_z = occupied.center.z - occupied.half_size.z;
        let max_x = occupied.center.x + occupied.half_size.x;
        let max_y = occupied.center.y + occupied.half_size.y;
        let max_z = occupied.center.z + occupied.half_size.z;
        let contact_bottom = part.primitive_bounds.center.z - part.primitive_bounds.half_size.z;
        let mut observed = false;
        for i in (bucket.begin as usize)..(bucket.end as usize) {
            let sample = &self.samples[self.hit_indices[i] as usize];
            if sample.center.x < min_x
                || sample.center.x >= max_x
                || sample.center.y < min_y
                || sample.center.y >= max_y
                || sample.center.z < min_z
                || sample.center.z >= max_z
            {
                continue;
            }
            observed = true;
            if part.support_contact != 0
                && sample.center.z + sample.half_size.z + self.resolution_m * 1e-9 < contact_bottom
            {
                continue;
            }
            if intersects_prepared(part, sample) {
                return false;
            }
        }
        observed
    }

    pub fn fit_surface(
        &self,
        expected: LtNavVec3,
        height_tolerance_m: f64,
        radius_m: f64,
        classification: bool,
    ) -> Option<LtNavTerrainSurface> {
        let residual_tolerance_m = if classification {
            0.05
        } else {
            (self.resolution_m * 0.1).max(0.001)
        };
        if !is_finite_vec3(expected)
            || !height_tolerance_m.is_finite()
            || height_tolerance_m < 0.0
            || !radius_m.is_finite()
            || radius_m <= 0.0
            || self.cell_buckets.is_empty()
        {
            return None;
        }
        let res = self.resolution_m;
        let fine_cell = |v: f64| -> i32 { (v / res).floor() as i32 };
        let center_x = fine_cell(expected.x);
        let center_y = fine_cell(expected.y);
        let low = self.cell(LtNavVec3 {
            x: expected.x - radius_m - res,
            y: expected.y - radius_m - res,
            z: expected.z - height_tolerance_m - res,
        });
        let high = self.cell(LtNavVec3 {
            x: expected.x + radius_m + res,
            y: expected.y + radius_m + res,
            z: expected.z + height_tolerance_m + res,
        });
        let radius_sq = radius_m * radius_m;
        let min_x = expected.x - radius_m;
        let max_x = expected.x + radius_m;
        let min_y = expected.y - radius_m;
        let max_y = expected.y + radius_m;
        let min_z = expected.z - height_tolerance_m;
        let max_z = expected.z + height_tolerance_m;

        let mut collected: Vec<SamplePoint> = Vec::with_capacity(64);
        let mut seq = 0u32;
        let mut search_begin = 0usize;
        let total_buckets = self.cell_buckets.len();
        for x in low.x..=high.x {
            if search_begin >= total_buckets {
                break;
            }
            for y in low.y..=high.y {
                if search_begin >= total_buckets {
                    break;
                }
                let target = TerrainCell { x, y, z: low.z };
                let mut it = search_begin
                    + self.cell_buckets[search_begin..].partition_point(|b| b.key < target);
                while it < total_buckets {
                    let bucket = self.cell_buckets[it];
                    if bucket.key.x != x || bucket.key.y != y || bucket.key.z > high.z {
                        break;
                    }
                    for idx in (bucket.begin as usize)..(bucket.end as usize) {
                        let sample = &self.samples[self.cell_indices[idx] as usize];
                        let mut collect = |point: LtNavVec3| {
                            let dx = point.x - expected.x;
                            let dy = point.y - expected.y;
                            if dx * dx + dy * dy > radius_sq
                                || (point.z - expected.z).abs() > height_tolerance_m
                            {
                                return;
                            }
                            collected.push(SamplePoint {
                                cx: fine_cell(point.x),
                                cy: fine_cell(point.y),
                                cz: fine_cell(point.z),
                                seq,
                                point,
                            });
                            seq += 1;
                        };
                        if classification {
                            collect(sample.center);
                        } else {
                            if sample.center.x + sample.half_size.x < min_x
                                || sample.center.x - sample.half_size.x > max_x
                                || sample.center.y + sample.half_size.y < min_y
                                || sample.center.y - sample.half_size.y > max_y
                                || sample.center.z + sample.half_size.z < min_z
                                || sample.center.z - sample.half_size.z > max_z
                            {
                                continue;
                            }
                            for_each_corner(sample, collect);
                        }
                    }
                    it += 1;
                }
                search_begin = it;
            }
        }
        if collected.is_empty() {
            return None;
        }
        collected.sort_unstable_by(|a, b| {
            a.cx.cmp(&b.cx)
                .then_with(|| a.cy.cmp(&b.cy))
                .then_with(|| a.cz.cmp(&b.cz))
                .then_with(|| a.seq.cmp(&b.seq))
        });
        let mut runs: Vec<(u32, u32)> = Vec::with_capacity(32);
        let mut seed = 0.0_f64;
        let mut seed_dist_sq = i64::MAX;
        let mut seed_height_error = f64::INFINITY;
        let mut run_begin = 0usize;
        while run_begin < collected.len() {
            let cx = collected[run_begin].cx;
            let cy = collected[run_begin].cy;
            let mut run_end = run_begin + 1;
            while run_end < collected.len()
                && collected[run_end].cx == cx
                && collected[run_end].cy == cy
            {
                run_end += 1;
            }
            let dx = (cx as i64) - (center_x as i64);
            let dy = (cy as i64) - (center_y as i64);
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= seed_dist_sq {
                for s in &collected[run_begin..run_end] {
                    let height_error = (s.point.z - expected.z).abs();
                    if dist_sq < seed_dist_sq
                        || (dist_sq == seed_dist_sq && height_error < seed_height_error)
                    {
                        seed = s.point.z;
                        seed_dist_sq = dist_sq;
                        seed_height_error = height_error;
                    }
                }
            }
            runs.push((run_begin as u32, run_end as u32));
            run_begin = run_end;
        }
        let result = fit_columns(
            &collected,
            &runs,
            expected,
            seed,
            self.resolution_m,
            residual_tolerance_m,
        )?;
        if (terrain_surface_height_at(&result, expected.x, expected.y) - expected.z).abs()
            > height_tolerance_m
        {
            return None;
        }
        Some(result)
    }

    pub fn explains(
        &self,
        occupied: &LtNavAabb,
        surface: &LtNavTerrainSurface,
    ) -> Option<f64> {
        let patch = surface.observed_bounds;
        const TOL: f64 = 1e-10;
        if (occupied.center.x - patch.center.x).abs() + occupied.half_size.x
            > patch.half_size.x + TOL
            || (occupied.center.y - patch.center.y).abs() + occupied.half_size.y
                > patch.half_size.y + TOL
        {
            return None;
        }
        if self.cell_buckets.is_empty() {
            return None;
        }
        let min_v = LtNavVec3 {
            x: occupied.center.x - occupied.half_size.x,
            y: occupied.center.y - occupied.half_size.y,
            z: occupied.center.z - occupied.half_size.z,
        };
        let max_v = LtNavVec3 {
            x: occupied.center.x + occupied.half_size.x,
            y: occupied.center.y + occupied.half_size.y,
            z: occupied.center.z + occupied.half_size.z,
        };
        let res = self.resolution_m;
        let low = self.cell(LtNavVec3 {
            x: min_v.x - res,
            y: min_v.y - res,
            z: min_v.z - res,
        });
        let high = self.cell(LtNavVec3 {
            x: max_v.x + res,
            y: max_v.y + res,
            z: max_v.z + res,
        });
        let residual_tolerance = (res * 0.1).max(0.001);
        let mut observed = false;
        let mut max_positive_residual = 0.0_f64;
        let mut search_begin = 0usize;
        let total_buckets = self.cell_buckets.len();
        for x in low.x..=high.x {
            if search_begin >= total_buckets {
                break;
            }
            for y in low.y..=high.y {
                if search_begin >= total_buckets {
                    break;
                }
                let target = TerrainCell { x, y, z: low.z };
                let mut it = search_begin
                    + self.cell_buckets[search_begin..].partition_point(|b| b.key < target);
                while it < total_buckets {
                    let bucket = self.cell_buckets[it];
                    if bucket.key.x != x || bucket.key.y != y || bucket.key.z > high.z {
                        break;
                    }
                    for idx in (bucket.begin as usize)..(bucket.end as usize) {
                        let sample = &self.samples[self.cell_indices[idx] as usize];
                        if sample.center.x + sample.half_size.x < min_v.x
                            || sample.center.x - sample.half_size.x >= max_v.x
                            || sample.center.y + sample.half_size.y < min_v.y
                            || sample.center.y - sample.half_size.y >= max_v.y
                            || sample.center.z + sample.half_size.z < min_v.z
                            || sample.center.z - sample.half_size.z >= max_v.z
                        {
                            continue;
                        }
                        let mut rejected = false;
                        for_each_corner(sample, |point| {
                            if point.x < min_v.x
                                || point.x >= max_v.x
                                || point.y < min_v.y
                                || point.y >= max_v.y
                                || point.z < min_v.z
                                || point.z >= max_v.z
                            {
                                return;
                            }
                            observed = true;
                            let residual = dot(surface.normal, point) + surface.offset_m;
                            if residual.abs() > residual_tolerance {
                                rejected = true;
                            }
                            max_positive_residual = max_positive_residual.max(residual);
                        });
                        if rejected {
                            return None;
                        }
                    }
                    it += 1;
                }
                search_begin = it;
            }
        }
        if observed {
            Some(max_positive_residual)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_wheel(spin: f64, tilt: f64) -> LtNavBodyPart {
        let co = spin.cos();
        let si = spin.sin();
        let ct = tilt.cos();
        let st = tilt.sin();
        LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: 0.10,
            },
            rotation: [
                co,
                -si,
                0.0,
                st * si,
                st * co,
                ct,
                -ct * si,
                -ct * co,
                st,
            ],
            half_size: LtNavVec3 {
                x: 0.10,
                y: 0.10,
                z: 0.025,
            },
            radius_m: 0.10,
            half_length_m: 0.025,
            shape: LT_NAV_SHAPE_CYLINDER,
            support_contact: 1,
        }
    }

    // Wheel bounds ignore spin; the round cylinder leaves its box corner empty.
    #[test]
    fn wheel_spin() {
        let pose = LtNavPose {
            position: LtNavVec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            yaw: 0.63,
        };
        let reference = part_bounds(&make_wheel(0.0, 0.0), &pose, 0.0, 0.0);
        for &spin in &[0.0, 0.25, PI / 4.0, PI / 2.0, 2.1] {
            let p = make_wheel(spin, 0.0);
            let b = part_bounds(&p, &pose, 0.0, 0.0);
            assert!((b.half_size.x - reference.half_size.x).abs() < 1e-12);
            assert!((b.half_size.y - reference.half_size.y).abs() < 1e-12);
            assert!((b.half_size.z - reference.half_size.z).abs() < 1e-12);
            assert!((primitive_lowest_z(&p, &pose) - 3.0).abs() < 1e-12);
            let empty_corner = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.085,
                    y: 0.0,
                    z: 0.015,
                },
                half_size: LtNavVec3 {
                    x: 0.005,
                    y: 0.01,
                    z: 0.005,
                },
            };
            assert!(!intersects_part(&p, &LtNavPose::default(), &empty_corner, 0.0, 0.0));
            let rim = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.10,
                    y: 0.0,
                    z: 0.10,
                },
                half_size: LtNavVec3::default(),
            };
            assert!(intersects_part(&p, &LtNavPose::default(), &rim, 0.0, 0.0));
        }
    }

    // Fits the inclined plane and keeps two floors at the same XY apart.
    #[test]
    fn two_floors() {
        let mut pts = Vec::new();
        for &offset in &[0.13_f64, 1.13_f64] {
            for ix in -20..=20 {
                for iy in -20..=20 {
                    let px = (ix as f64 + 0.5) * 0.01;
                    let py = (iy as f64 + 0.5) * 0.01;
                    pts.push(LtNavVec3 {
                        x: px,
                        y: py,
                        z: offset + 0.08 * px,
                    });
                }
            }
        }
        let terrain = NavTerrain::from_points(&pts, 0.05).unwrap();
        let lower = terrain
            .fit_surface(
                LtNavVec3 {
                    x: 0.025,
                    y: 0.025,
                    z: 0.132,
                },
                1.1,
                0.13,
                false,
            )
            .unwrap();
        let upper = terrain
            .fit_surface(
                LtNavVec3 {
                    x: 0.025,
                    y: 0.025,
                    z: 1.132,
                },
                1.1,
                0.13,
                false,
            )
            .unwrap();
        assert!((terrain_surface_height_at(&lower, 0.025, 0.025) - 0.132).abs() < 1e-12);
        assert!((terrain_surface_height_at(&upper, 0.025, 0.025) - 1.132).abs() < 1e-12);
        let lower_cell = LtNavAabb {
            center: LtNavVec3 {
                x: 0.025,
                y: 0.025,
                z: 0.125,
            },
            half_size: LtNavVec3 {
                x: 0.025,
                y: 0.025,
                z: 0.025,
            },
        };
        assert!(terrain.explains(&lower_cell, &lower).is_some());
        assert!(terrain.explains(&lower_cell, &upper).is_none());
    }

    fn v(x: f64, y: f64, z: f64) -> LtNavVec3 {
        LtNavVec3 { x, y, z }
    }

    fn plane(offset: f64, slope: f64) -> Vec<LtNavVec3> {
        let mut points = Vec::new();
        for ix in -30..=30 {
            for iy in -30..=30 {
                let px = (ix as f64 + 0.5) * 0.01;
                let py = (iy as f64 + 0.5) * 0.01;
                points.push(v(px, py, offset + slope * px));
            }
        }
        points
    }

    fn cube_part(shape: i32, center: LtNavVec3, half: f64) -> LtNavBodyPart {
        LtNavBodyPart {
            center,
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: v(half, half, half),
            radius_m: if shape == LT_NAV_SHAPE_SPHERE { half } else { 0.0 },
            half_length_m: 0.0,
            shape,
            support_contact: 0,
        }
    }

    // World XY margin tightens a slope cell but never pads a level floor.
    #[test]
    fn slope_margin() {
        let origin = LtNavPose::default();
        let cell = LtNavAabb {
            center: v(0.025, 0.025, 0.125),
            half_size: v(0.025, 0.025, 0.025),
        };
        let part = cube_part(LT_NAV_SHAPE_BOX, v(0.025, 0.025, 0.17), 0.01);
        let slope = NavTerrain::from_points(&plane(0.13, 0.4), 0.05).unwrap();
        let surface = slope
            .fit_surface(v(0.025, 0.025, 0.14), 0.06, 0.13, false)
            .unwrap();
        assert!(slope.explains(&cell, &surface).is_some());
        assert!(terrain_cell_clear(&slope, &part, &origin, 0.0, &cell, &surface, 0.0));
        assert!(!terrain_cell_clear(&slope, &part, &origin, 0.0, &cell, &surface, 0.08));
        let flat = NavTerrain::from_points(&plane(0.13, 0.0), 0.05).unwrap();
        let floor = flat
            .fit_surface(v(0.025, 0.025, 0.13), 0.06, 0.13, false)
            .unwrap();
        assert!(terrain_cell_clear(&flat, &part, &origin, 0.0, &cell, &floor, 0.08));
    }

    // A measured bump above the fitted plane keeps the cell occupied.
    #[test]
    fn bump_blocks() {
        let origin = LtNavPose::default();
        let mut points = plane(0.01, 0.0);
        points.push(v(0.025, 0.025, 0.014));
        let terrain = NavTerrain::from_points(&points, 0.05).unwrap();
        let surface = terrain
            .fit_surface(v(0.025, 0.025, 0.01), 0.06, 0.13, false)
            .unwrap();
        let sphere = cube_part(LT_NAV_SHAPE_SPHERE, v(0.025, 0.025, 0.022), 0.01);
        let cell = LtNavAabb {
            center: v(0.025, 0.025, 0.025),
            half_size: v(0.025, 0.025, 0.025),
        };
        let rise = terrain.explains(&cell, &surface).unwrap();
        let clearance = primitive_plane_clearance(&sphere, &origin, &surface, 0.0);
        assert!(clearance > 0.0 && rise > clearance);
        assert!(!terrain_cell_clear(&terrain, &sphere, &origin, 0.0, &cell, &surface, 0.0));
    }

    // A support contact fits the floor at its own foot height, not the lower layer.
    #[test]
    fn foot_layer() {
        let origin = LtNavPose::default();
        let mut points = plane(0.0, 0.0);
        points.extend(plane(0.05, 0.0));
        let terrain = NavTerrain::from_points(&points, 0.05).unwrap();
        let mut foot = cube_part(LT_NAV_SHAPE_SPHERE, v(0.025, 0.025, 0.075), 0.025);
        foot.support_contact = 1;
        let surface =
            part_terrain_surface(&terrain, &foot, &origin, 0.0, 0.05, 0.0, 0.0).unwrap();
        assert!((terrain_surface_height_at(&surface, 0.025, 0.025) - 0.05).abs() < 1e-12);
        assert!(primitive_plane_clearance(&foot, &origin, &surface, 0.0).abs() < 1e-12);
    }
}
