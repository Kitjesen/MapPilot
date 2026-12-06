//! Articulated multi-part `Body` occupancy, swept collision, dynamic predictions, and departure clearance.

use super::*;

impl ScanGrid {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn body_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        use_body_heading: bool,
        future_sweep: bool,
    ) -> bool {
        let Some(body) = self.body.as_ref() else {
            return false;
        };
        if self.predictions.is_empty() {
            return false;
        }
        if use_body_heading && !self.body_headings.is_empty() {
            let target_yaw = *self.body_headings.last().unwrap();
            if start_ahead_s <= 1e-9
                && self.at_robot_position(start)
                && self.body_prediction_intersects(
                    start,
                    self.robot_yaw,
                    start,
                    target_yaw,
                    0.0,
                    0.0,
                    false,
                    future_sweep,
                )
            {
                return true;
            }
            return self.body_prediction_intersects(
                start,
                target_yaw,
                end,
                target_yaw,
                start_ahead_s,
                end_ahead_s,
                false,
                future_sweep,
            );
        }

        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        let pose_at = |fraction: f64| -> LtNavPose {
            LtNavPose {
                position: LtNavVec3 {
                    x: start[0] + fraction * (end[0] - start[0]),
                    y: start[1] + fraction * (end[1] - start[1]),
                    z: start[2] + fraction * (end[2] - start[2]),
                },
                yaw: start_yaw + fraction * yaw_delta,
            }
        };
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.effective_resolution());

        for pred in &self.predictions {
            let center_at = |ahead: f64| -> LtNavVec3 {
                let fraction =
                    ((self.prediction_age_s + ahead) / self.prediction_horizon_s).clamp(0.0, 1.0);
                LtNavVec3 {
                    x: pred.start_x + fraction * (pred.end_x - pred.start_x),
                    y: pred.start_y + fraction * (pred.end_y - pred.start_y),
                    z: 0.0,
                }
            };
            let intersects = |mut from: LtNavPose,
                              mut to: LtNavPose,
                              first: LtNavVec3,
                              last: LtNavVec3,
                              obstacle: LtNavAabb|
             -> bool {
                from.position.x -= first.x;
                from.position.y -= first.y;
                to.position.x -= last.x;
                to.position.y -= last.y;
                let distance = body::sweep_bound(body.sweep_radius, &from, &to);
                let samples = 1.max((distance / spacing).ceil() as i32);
                let padding = distance / (2.0 * (samples as f64));
                let turn = body::shortest_yaw_delta(from.yaw, to.yaw);
                for sample in 0..samples {
                    let fraction = ((sample as f64) + 0.5) / (samples as f64);
                    let pose = LtNavPose {
                        position: LtNavVec3 {
                            x: from.position.x + fraction * (to.position.x - from.position.x),
                            y: from.position.y + fraction * (to.position.y - from.position.y),
                            z: from.position.z + fraction * (to.position.z - from.position.z),
                        },
                        yaw: from.yaw + fraction * turn,
                    };
                    for part in &body.parts {
                        if body::intersects_part(
                            part,
                            &pose,
                            &obstacle,
                            body.margin_m + padding,
                            body.horizontal_margin_m,
                        ) {
                            return true;
                        }
                    }
                }
                false
            };

            let mut obstacle = LtNavAabb {
                center: LtNavVec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.5 * (pred.min_z + pred.max_z),
                },
                half_size: LtNavVec3 {
                    x: pred.radius,
                    y: pred.radius,
                    z: 0.5 * (pred.max_z - pred.min_z),
                },
            };

            if future_sweep {
                let current = center_at(0.0);
                let center = LtNavVec3 {
                    x: 0.5 * (current.x + pred.end_x),
                    y: 0.5 * (current.y + pred.end_y),
                    z: 0.0,
                };
                obstacle.half_size.x += 0.5 * (pred.end_x - current.x).abs();
                obstacle.half_size.y += 0.5 * (pred.end_y - current.y).abs();
                if intersects(pose_at(0.0), pose_at(1.0), center, center, obstacle) {
                    return true;
                }
            } else if end_ahead_s == start_ahead_s {
                let center = center_at(start_ahead_s);
                if intersects(pose_at(0.0), pose_at(1.0), center, center, obstacle) {
                    return true;
                }
            } else {
                let split = (self.prediction_horizon_s - self.prediction_age_s)
                    .clamp(start_ahead_s, end_ahead_s);
                let times = [start_ahead_s, split, end_ahead_s];
                for piece in 0..2 {
                    if times[piece + 1] <= times[piece] {
                        continue;
                    }
                    let first = (times[piece] - start_ahead_s) / (end_ahead_s - start_ahead_s);
                    let last = (times[piece + 1] - start_ahead_s) / (end_ahead_s - start_ahead_s);
                    if intersects(
                        pose_at(first),
                        pose_at(last),
                        center_at(times[piece]),
                        center_at(times[piece + 1]),
                        obstacle,
                    ) {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        if self.body.is_some() {
            return self
                .body_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0, true, true);
        }
        let intersects = |from_pt: [f64; 3],
                          from_yaw: f64,
                          to_pt: [f64; 3],
                          to_yaw: f64,
                          padding: f64|
         -> bool {
            let age_fraction = (self.prediction_age_s / self.prediction_horizon_s).clamp(0.0, 1.0);
            for pred in &self.predictions {
                let radius = pred.radius + padding;
                if from_pt[2].max(to_pt[2]) < pred.min_z || from_pt[2].min(to_pt[2]) > pred.max_z {
                    continue;
                }
                let current = [
                    pred.start_x + age_fraction * (pred.end_x - pred.start_x),
                    pred.start_y + age_fraction * (pred.end_y - pred.start_y),
                ];
                let pred_end = [pred.end_x, pred.end_y];
                for sign in [-1.0_f64, 1.0_f64] {
                    let from = [
                        from_pt[0] + sign * self.cylinder_offset * from_yaw.cos(),
                        from_pt[1] + sign * self.cylinder_offset * from_yaw.sin(),
                    ];
                    let to = [
                        to_pt[0] + sign * self.cylinder_offset * to_yaw.cos(),
                        to_pt[1] + sign * self.cylinder_offset * to_yaw.sin(),
                    ];
                    if segment_squared(from, to, current, pred_end) <= radius * radius {
                        return true;
                    }
                }
            }
            false
        };

        if self.body_headings.is_empty() {
            return intersects(start, start_yaw, end, end_yaw, 0.0);
        }
        if self.at_robot_position(start) {
            for &yaw in &self.body_headings {
                if intersects(start, yaw, start, yaw, self.heading_sweep_padding) {
                    return true;
                }
            }
        }
        let target_yaw = *self.body_headings.last().unwrap();
        intersects(start, target_yaw, end, target_yaw, 0.0)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn timed_prediction_intersects(
        &self,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        use_body_heading: bool,
    ) -> bool {
        if self.predictions.is_empty() {
            return false;
        }
        if self.body.is_some() {
            return self.body_prediction_intersects(
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                use_body_heading,
                false,
            );
        }
        if use_body_heading && !self.body_headings.is_empty() {
            if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
                let fraction = (self.prediction_age_s / self.prediction_horizon_s).clamp(0.0, 1.0);
                for &yaw in &self.body_headings {
                    let cy = yaw.cos();
                    let sy = yaw.sin();
                    for pred in &self.predictions {
                        if start[2] < pred.min_z || start[2] > pred.max_z {
                            continue;
                        }
                        let center = [
                            pred.start_x + fraction * (pred.end_x - pred.start_x),
                            pred.start_y + fraction * (pred.end_y - pred.start_y),
                        ];
                        let radius = pred.radius + self.heading_sweep_padding;
                        for sign in [-1.0_f64, 1.0_f64] {
                            let pt = [
                                start[0] + sign * self.cylinder_offset * cy,
                                start[1] + sign * self.cylinder_offset * sy,
                            ];
                            if point_segment_squared(center, pt, pt) <= radius * radius {
                                return true;
                            }
                        }
                    }
                }
            }
            let target_yaw = *self.body_headings.last().unwrap();
            return self.timed_prediction_intersects(
                start,
                target_yaw,
                end,
                target_yaw,
                start_ahead_s,
                end_ahead_s,
                false,
            );
        }

        let from_yaw = start_yaw;
        let to_yaw = end_yaw;
        let c_from = from_yaw.cos();
        let s_from = from_yaw.sin();
        let c_to = to_yaw.cos();
        let s_to = to_yaw.sin();
        let split = (self.prediction_horizon_s - self.prediction_age_s)
            .clamp(start_ahead_s, end_ahead_s);
        let times = [start_ahead_s, split, end_ahead_s];

        for pred in &self.predictions {
            let radius = pred.radius;
            let r_sq = radius * radius;
            if start[2].max(end[2]) < pred.min_z || start[2].min(end[2]) > pred.max_z {
                continue;
            }
            let center_at = |ahead: f64| -> [f64; 2] {
                let f =
                    ((self.prediction_age_s + ahead) / self.prediction_horizon_s).clamp(0.0, 1.0);
                [
                    pred.start_x + f * (pred.end_x - pred.start_x),
                    pred.start_y + f * (pred.end_y - pred.start_y),
                ]
            };
            for sign in [-1.0_f64, 1.0_f64] {
                let from = [
                    start[0] + sign * self.cylinder_offset * c_from,
                    start[1] + sign * self.cylinder_offset * s_from,
                ];
                let to = [
                    end[0] + sign * self.cylinder_offset * c_to,
                    end[1] + sign * self.cylinder_offset * s_to,
                ];
                if end_ahead_s == start_ahead_s {
                    if point_segment_squared(center_at(start_ahead_s), from, to) <= r_sq {
                        return true;
                    }
                    continue;
                }
                let rel_at = |ahead: f64| -> [f64; 2] {
                    let f = if end_ahead_s > start_ahead_s {
                        (ahead - start_ahead_s) / (end_ahead_s - start_ahead_s)
                    } else {
                        0.0
                    };
                    let center = center_at(ahead);
                    [
                        from[0] + f * (to[0] - from[0]) - center[0],
                        from[1] + f * (to[1] - from[1]) - center[1],
                    ]
                };
                for i in 0..2 {
                    if point_segment_squared([0.0, 0.0], rel_at(times[i]), rel_at(times[i + 1]))
                        <= r_sq
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn body_pose_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        center: [f64; 3],
        yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        extra_margin: f64,
        excluded_cells: &[usize],
        mut occupied_cells: Option<&mut Vec<usize>>,
        mut part_surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> i32 {
        if !self.valid || !finite_vec3(center) || !yaw.is_finite() {
            return -1;
        }
        let margin = base_margin + extra_margin;
        if self.no_go_pose_body(body, center, yaw, margin, horizontal_margin) {
            return 1;
        }
        let grid_pt = self.to_grid_point(center);
        let pose = LtNavPose {
            position: LtNavVec3 {
                x: grid_pt[0],
                y: grid_pt[1],
                z: grid_pt[2],
            },
            yaw: yaw + self.grid_from_planning_yaw,
        };
        let resolution = self.resolution;
        let half_res = 0.5 * resolution;
        let ground_height = body::nominal_ground_height(&body.parts, &pose);
        let terrain = self.terrain.as_deref();
        let has_excluded = !excluded_cells.is_empty();
        let sx = self.size_x;
        let sy = self.size_y;
        let sz = self.size_z;
        let sx_u = sx as usize;
        let sy_u = sy as usize;
        let meas = bits.measured;

        for (part_idx, part) in body.parts.iter().enumerate() {
            let geometry = body::prepare_part(part, &pose, margin, horizontal_margin);
            let bounds = geometry.bounds;
            let min_x = bounds.center.x - bounds.half_size.x;
            let min_y = bounds.center.y - bounds.half_size.y;
            let min_z = bounds.center.z - bounds.half_size.z;
            let max_x = bounds.center.x + bounds.half_size.x;
            let max_y = bounds.center.y + bounds.half_size.y;
            let max_z = bounds.center.z + bounds.half_size.z;
            if min_x <= self.aabb_min[0]
                || min_y <= self.aabb_min[1]
                || min_z <= self.aabb_min[2]
                || max_x >= self.aabb_max[0]
                || max_y >= self.aabb_max[1]
                || max_z >= self.aabb_max[2]
            {
                return -1;
            }
            let x0 = ((min_x - CONTACT_EPSILON - self.aabb_min[0]) / resolution).floor() as i32;
            let y0 = ((min_y - CONTACT_EPSILON - self.aabb_min[1]) / resolution).floor() as i32;
            let z0 = ((min_z - CONTACT_EPSILON - self.aabb_min[2]) / resolution).floor() as i32;
            let x1 = ((max_x + CONTACT_EPSILON - self.aabb_min[0]) / resolution).floor() as i32;
            let y1 = ((max_y + CONTACT_EPSILON - self.aabb_min[1]) / resolution).floor() as i32;
            let z1 = ((max_z + CONTACT_EPSILON - self.aabb_min[2]) / resolution).floor() as i32;

            let mut fitted_surface = false;
            let mut surface: Option<LtNavTerrainSurface> = None;
            let mut cached_surface: Option<LtNavTerrainSurface> = None;
            if let (Some(_), Some(cache)) = (terrain, part_surface_cache.as_deref()) {
                if let Some(Some(cs)) = cache.get(part_idx) {
                    let prim = &geometry.primitive_bounds;
                    let patch = &cs.observed_bounds;
                    let expected = if part.support_contact != 0 {
                        prim.center.z - prim.half_size.z
                    } else {
                        ground_height
                    };
                    if (prim.center.x - patch.center.x).abs() <= patch.half_size.x
                        && (prim.center.y - patch.center.y).abs() <= patch.half_size.y
                        && (body::terrain_surface_height_at(cs, prim.center.x, prim.center.y)
                            - expected)
                            .abs()
                            <= resolution + 0.03
                    {
                        cached_surface = Some(*cs);
                    }
                }
            }

            for z in z0..=z1 {
                if z < 0 || z >= sz {
                    return -1;
                }
                let cz = self.aabb_min[2] + ((z as f64) + 0.5) * resolution;
                let z_plane = (z as usize) * sy_u;
                for y in y0..=y1 {
                    if y < 0 || y >= sy {
                        return -1;
                    }
                    let cy = self.aabb_min[1] + ((y as f64) + 0.5) * resolution;
                    let row_base = (z_plane + (y as usize)) * sx_u;
                    for x in x0..=x1 {
                        if x < 0 || x >= sx {
                            return -1;
                        }
                        let linear = row_base + (x as usize);
                        if !Self::measured_linear(meas, linear) {
                            continue;
                        }
                        if has_excluded && excluded_cells.binary_search(&linear).is_ok() {
                            continue;
                        }
                        let cell = LtNavAabb {
                            center: LtNavVec3 {
                                x: self.aabb_min[0] + ((x as f64) + 0.5) * resolution,
                                y: cy,
                                z: cz,
                            },
                            half_size: LtNavVec3 {
                                x: half_res,
                                y: half_res,
                                z: half_res,
                            },
                        };
                        if !body::intersects_prepared(&geometry, &cell)
                            || body::allows_ground_contact(&geometry, &cell)
                        {
                            continue;
                        }
                        if let Some(t) = terrain {
                            if t.hit_bounds_clear(&geometry, &cell) {
                                continue;
                            }
                            if let Some(cs) = cached_surface.as_ref() {
                                if body::terrain_cell_clear(
                                    t,
                                    part,
                                    &pose,
                                    margin,
                                    &cell,
                                    cs,
                                    horizontal_margin,
                                ) {
                                    continue;
                                }
                            }
                            if !fitted_surface {
                                cached_surface = None;
                                surface = body::part_terrain_surface(
                                    t,
                                    part,
                                    &pose,
                                    ground_height,
                                    resolution,
                                    margin,
                                    horizontal_margin,
                                );
                                fitted_surface = true;
                                if let (Some(cache), Some(s)) =
                                    (part_surface_cache.as_deref_mut(), surface)
                                {
                                    if part_idx < cache.len() {
                                        cache[part_idx] = Some(s);
                                    }
                                }
                            }
                            if let Some(s) = surface.as_ref() {
                                if body::terrain_cell_clear(
                                    t,
                                    part,
                                    &pose,
                                    margin,
                                    &cell,
                                    s,
                                    horizontal_margin,
                                ) {
                                    continue;
                                }
                            }
                        }
                        if let Some(out) = occupied_cells.as_deref_mut() {
                            out.push(linear);
                        } else {
                            return 1;
                        }
                    }
                }
            }
        }
        if occupied_cells.as_ref().is_some_and(|v| !v.is_empty()) {
            1
        } else {
            0
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn body_sweep_occupancy_impl(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        sweep_radius: f64,
        excluded_cells: &[usize],
    ) -> i32 {
        let mut local_cache = if self.terrain.is_some() {
            Some(PartSurfaceCache::new(body.parts.len()))
        } else {
            None
        };
        self.body_sweep_occupancy_with_slice(
            bits,
            body,
            start,
            start_yaw,
            end,
            end_yaw,
            base_margin,
            horizontal_margin,
            sweep_radius,
            excluded_cells,
            false,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    /// Swept body occupancy check using a caller-owned terrain surface cache slice
    /// (reset before return so surfaces are never carried across segments).
    /// Returns `(state, end_clean)` where `end_clean` is true only when `state == 0`
    /// and no cached terrain surface was populated during the segment, guaranteeing
    /// that an adjacent segment starting at `(end, end_yaw)` can skip its start pose
    /// with bit-for-bit equivalence.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn body_sweep_occupancy_with_slice(
        &self,
        bits: ScanBitmaps<'_>,
        body: &ScanBody,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        base_margin: f64,
        horizontal_margin: f64,
        sweep_radius: f64,
        excluded_cells: &[usize],
        skip_start_pose: bool,
        mut cache_slice: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, bool) {
        if !self.valid
            || !start_yaw.is_finite()
            || !end_yaw.is_finite()
            || !finite_vec3(start)
            || !finite_vec3(end)
        {
            return (-1, false);
        }
        let from = LtNavPose {
            position: LtNavVec3 {
                x: start[0],
                y: start[1],
                z: start[2],
            },
            yaw: start_yaw,
        };
        let to = LtNavPose {
            position: LtNavVec3 {
                x: end[0],
                y: end[1],
                z: end[2],
            },
            yaw: end_yaw,
        };
        let distance = body::sweep_bound(sweep_radius, &from, &to);

        let reset_and_check_clean = |cache: &mut Option<&mut [Option<LtNavTerrainSurface>]>| -> bool {
            if let Some(c) = cache.as_deref_mut() {
                if c.iter().any(Option::is_some) {
                    c.fill(None);
                    return false;
                }
            }
            true
        };

        if !skip_start_pose {
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                start,
                start_yaw,
                base_margin,
                horizontal_margin,
                0.0,
                excluded_cells,
                None,
                cache_slice.as_deref_mut(),
            );
            if start_state != 0 || distance <= 1e-12 {
                let clean = reset_and_check_clean(&mut cache_slice);
                return (start_state, start_state == 0 && clean);
            }
        } else if distance <= 1e-12 {
            return (0, true);
        }

        let end_state = self.body_pose_occupancy_impl(
            bits,
            body,
            end,
            end_yaw,
            base_margin,
            horizontal_margin,
            0.0,
            excluded_cells,
            None,
            cache_slice.as_deref_mut(),
        );
        if end_state != 0 {
            let _ = reset_and_check_clean(&mut cache_slice);
            return (end_state, false);
        }
        let spacing = BODY_SWEEP_SPACING_M.min(0.25 * self.resolution);
        let samples = 1.max((distance / spacing).ceil() as i32);
        let padding = distance / (2.0 * (samples as f64));
        let yaw_delta = body::shortest_yaw_delta(start_yaw, end_yaw);
        for sample in 0..samples {
            let t = ((sample as f64) + 0.5) / (samples as f64);
            let state = self.body_pose_occupancy_impl(
                bits,
                body,
                [
                    start[0] + t * (end[0] - start[0]),
                    start[1] + t * (end[1] - start[1]),
                    start[2] + t * (end[2] - start[2]),
                ],
                start_yaw + t * yaw_delta,
                base_margin,
                horizontal_margin,
                padding,
                excluded_cells,
                None,
                cache_slice.as_deref_mut(),
            );
            if state != 0 {
                let _ = reset_and_check_clean(&mut cache_slice);
                return (state, false);
            }
        }
        let clean = reset_and_check_clean(&mut cache_slice);
        (0, clean)
    }

    pub fn measured_segment_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        use_body_heading: bool,
    ) -> i32 {
        let mut local_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.measured_segment_occupancy_step(
            bits,
            start,
            start_yaw,
            end,
            end_yaw,
            use_body_heading,
            false,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn measured_segment_occupancy_step(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        use_body_heading: bool,
        skip_start_pose: bool,
        mut surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, bool) {
        if self.no_go_sweep_impl(start, start_yaw, end, end_yaw, skip_start_pose) {
            return (1, false);
        }
        if !self.check_obstacle {
            return (0, true);
        }
        if let Some(body) = self.body.as_ref() {
            if use_body_heading && !self.body_headings.is_empty() {
                let target_yaw = *self.body_headings.last().unwrap();
                if self.at_robot_position(start)
                    && normalize_angle(target_yaw - self.robot_yaw).abs() > 1e-9
                {
                    let (turn, _) = self.body_sweep_occupancy_with_slice(
                        bits,
                        body,
                        start,
                        self.robot_yaw,
                        start,
                        target_yaw,
                        body.margin_m,
                        body.horizontal_margin_m,
                        body.sweep_radius,
                        &[],
                        false,
                        surface_cache.as_deref_mut(),
                    );
                    if turn != 0 {
                        return (turn, false);
                    }
                }
                return self.body_sweep_occupancy_with_slice(
                    bits,
                    body,
                    start,
                    target_yaw,
                    end,
                    target_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    body.sweep_radius,
                    &[],
                    skip_start_pose,
                    surface_cache,
                );
            }
            return self.body_sweep_occupancy_with_slice(
                bits,
                body,
                start,
                start_yaw,
                end,
                end_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                body.sweep_radius,
                &[],
                skip_start_pose,
                surface_cache,
            );
        }
        let start_grid = self.to_grid_point(start);
        let end_grid = self.to_grid_point(end);
        let offset = |yaw: f64| -> [f64; 2] {
            let gy = yaw + self.grid_from_planning_yaw;
            [self.cylinder_offset * gy.cos(), self.cylinder_offset * gy.sin()]
        };
        let check = |from: [f64; 3], from_off: [f64; 2], to: [f64; 3], to_off: [f64; 2]| -> i32 {
            for sign in [1.0_f64, -1.0_f64] {
                let state = self.occupied_grid_segment(
                    bits,
                    [
                        from[0] + sign * from_off[0],
                        from[1] + sign * from_off[1],
                        from[2],
                    ],
                    [to[0] + sign * to_off[0], to[1] + sign * to_off[1], to[2]],
                    false,
                );
                if state != 0 {
                    return state;
                }
            }
            0
        };
        if !use_body_heading || self.body_headings.is_empty() {
            let s = check(start_grid, offset(start_yaw), end_grid, offset(end_yaw));
            return (s, s == 0);
        }
        if self.at_robot_position(start) {
            let mut previous = offset(self.body_headings[0]);
            for &h_yaw in &self.body_headings {
                let current = offset(h_yaw);
                let state = check(start_grid, previous, start_grid, current);
                if state != 0 {
                    return (state, false);
                }
                previous = current;
            }
        }
        let target = offset(*self.body_headings.last().unwrap());
        let s = check(start_grid, target, end_grid, target);
        (s, s == 0)
    }

    #[inline]
    pub fn inflated_occupancy(&self, bits: ScanBitmaps<'_>, center: [f64; 3], yaw: f64) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.no_go_pose(center, yaw, 0.0) {
            return 1;
        }
        if !self.check_obstacle {
            return 0;
        }
        if self.timed_prediction_intersects(center, yaw, center, yaw, 0.0, 0.0, true) {
            return 1;
        }
        if self.body.is_some() || !self.body_headings.is_empty() {
            return self.measured_segment_occupancy(bits, center, yaw, center, yaw, true);
        }
        self.cylinder_occupancy(bits, center, yaw)
    }

    #[inline]
    pub fn segment_inflated_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        if self.check_obstacle
            && self.timed_prediction_intersects(start, start_yaw, end, end_yaw, 0.0, 0.0, true)
        {
            return 1;
        }
        self.measured_segment_occupancy(bits, start, start_yaw, end, end_yaw, true)
    }

    pub fn boundary_departure_free(
        &self,
        bits: ScanBitmaps<'_>,
        start_pos: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
    ) -> bool {
        if self.no_go_sweep(start_pos, start_yaw, end, start_yaw) {
            return false;
        }
        if let Some(body) = self.body.as_ref() {
            if !self.valid
                || (start_pos[2] - end[2]).abs() > 1e-6
                || distance_2d(start_pos, end) > 0.5
                || self.body_prediction_intersects(
                    start_pos, start_yaw, end, start_yaw, 0.0, 0.0, false, true,
                )
                || self.body_pose_occupancy_impl(
                    bits,
                    body,
                    end,
                    start_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    0.0,
                    &[],
                    None,
                    None,
                ) != 0
            {
                return false;
            }
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                None,
            );
            if start_state < 0 {
                return false;
            }
            if start_state == 0 {
                return self.body_sweep_occupancy_impl(
                    bits,
                    body,
                    start_pos,
                    start_yaw,
                    end,
                    start_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    body.sweep_radius,
                    &[],
                ) == 0;
            }

            // Source primitives (zero margin) must remain clear along the entire exit.
            if self.body_sweep_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                end,
                start_yaw,
                0.0,
                0.0,
                body.source_sweep_radius,
                &[],
            ) != 0
            {
                return false;
            }

            // Collect initial overlapping buffer cells with sweep midpoint padding.
            let mut initial_cells = Vec::new();
            let padding = 0.5 * BODY_SWEEP_SPACING_M.min(0.25 * self.effective_resolution());
            if self.body_pose_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                padding,
                &[],
                Some(&mut initial_cells),
                None,
            ) < 0
            {
                return false;
            }
            initial_cells.sort_unstable();
            initial_cells.dedup();
            return self.body_sweep_occupancy_impl(
                bits,
                body,
                start_pos,
                start_yaw,
                end,
                start_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                body.sweep_radius,
                &initial_cells,
            ) == 0;
        }

        if self.prediction_intersects(start_pos, start_yaw, end, start_yaw) {
            return false;
        }
        if !self.valid
            || !start_yaw.is_finite()
            || (start_pos[2] - end[2]).abs() > 1e-6
            || distance_2d(start_pos, end) > 0.5
            || self.inflated_occupancy(bits, end, start_yaw) != 0
        {
            return false;
        }
        let cy = start_yaw.cos();
        let sy = start_yaw.sin();
        let to_grid = |p: [f64; 3], sign: f64| -> [f64; 3] {
            self.to_grid_point([
                p[0] + sign * self.cylinder_offset * cy,
                p[1] + sign * self.cylinder_offset * sy,
                p[2],
            ])
        };
        for sign in [-1.0_f64, 1.0_f64] {
            if self.occupied_grid_segment(bits, to_grid(start_pos, sign), to_grid(end, sign), true)
                != 0
            {
                return false;
            }
        }
        true
    }

    /// Upstream `GridMap::getInflateOccupancySegment` helper.
    pub fn inflate_occupancy_segment(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
    ) -> i32 {
        if !self.valid {
            return -1;
        }
        let dx = end[0] - start[0];
        let dy = end[1] - start[1];
        let dz = end[2] - start[2];
        let norm = (dx * dx + dy * dy + dz * dz).sqrt();
        let res = self.effective_resolution();
        let steps = 1.max((norm / res).ceil() as i32);
        let turn = (end_yaw - start_yaw).sin().atan2((end_yaw - start_yaw).cos());
        let clear_departure = self.allow_boundary_departure
            && turn.abs() <= 1e-6
            && self.at_robot_position(start)
            && self.boundary_departure_free(bits, start, start_yaw, end);
        for i in 0..=steps {
            if i == 0 && clear_departure {
                continue;
            }
            let frac = (i as f64) / (steps as f64);
            let occ = self.cylinder_occupancy(
                bits,
                [
                    start[0] + frac * dx,
                    start[1] + frac * dy,
                    start[2] + frac * dz,
                ],
                start_yaw + frac * turn,
            );
            if occ != 0 {
                return occ;
            }
        }
        0
    }

    /// Upstream `GridMap::getTrajectoryOccupancy` helper (uses `inflate_occupancy_segment` + `apply_clearance_departure`).
    #[allow(clippy::too_many_arguments)]
    pub fn upstream_trajectory_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_time: f64,
        end_time: f64,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> i32 {
        let heading = |v: [f64; 3], fallback: f64| -> f64 {
            if v[0].hypot(v[1]) > 0.03 {
                v[1].atan2(v[0])
            } else {
                fallback
            }
        };
        let fallback_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let start_yaw = heading(velocity, fallback_yaw);
        let end_yaw = heading(end_velocity, start_yaw);
        if let Some(prev) = previous_heading {
            *prev = Some(end_yaw);
        }
        let state = self.inflate_occupancy_segment(bits, start, start_yaw, end, end_yaw);
        match departure {
            None => state,
            Some(dep) => self.apply_clearance_departure(
                bits, state, dep, start, start_yaw, end, end_yaw, start_time, end_time, false,
            ),
        }
    }
}
