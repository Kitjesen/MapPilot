use super::*;

#[inline(always)]
pub(super) fn padded_half_size(part: &LtNavBodyPart, margin: f64) -> [f64; 3] {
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

pub(super) fn transform_part(part: &LtNavBodyPart, pose: &LtNavPose, margin: f64) -> WorldPart {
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
pub(super) fn world_bounds(part: &WorldPart) -> LtNavAabb {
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
pub(super) fn horizontal_expansion(mut box_aabb: LtNavAabb, margin: f64) -> LtNavAabb {
    box_aabb.half_size.x += margin;
    box_aabb.half_size.y += margin;
    box_aabb
}

#[inline]
pub(super) fn source_bounds(part: &LtNavBodyPart, world: &WorldPart) -> LtNavAabb {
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
pub(super) fn separates<const UNIT_AXIS: bool>(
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

pub(super) fn geometry_intersects(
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
pub(super) struct TerrainCell {
    pub(super) x: i32,
    pub(super) y: i32,
    pub(super) z: i32,
}

