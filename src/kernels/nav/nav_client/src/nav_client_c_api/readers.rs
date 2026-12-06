#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]

use std::ffi::{c_char, c_int, c_void};
use std::ptr;
use std::slice;
use std::time::Instant;

use crate::client::yaw_from_quat;

use super::types::*;
use super::{
    cloud_xyzi_layout, fill_goal_status, grid_header_from_msg, opt_cstr, stamp_to_s, with_handle,
    write_cloud_xyzi, write_fixed, NavClientHandle, JOINT_STATE_MAX_JOINTS,
    TRAVERSABILITY_MAX_CELLS,
};

// ============================================================================
// Telemetry & Event Reader Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_navigation_state(
    handle: *mut c_void,
    state: *mut CNavigationState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ns, _, _)) = c.nav_state_sub.take_latest()? {
            st.latest_nav_state = Some(ns);
        }
        let Some(ref ns) = st.latest_nav_state else {
            return Ok(0);
        };
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&ns.header.stamp);
        write_fixed(&mut dst.frame_id, &ns.header.frame_id);
        write_fixed(&mut dst.boot_id, &ns.boot_id);
        dst.sequence = ns.state_sequence;
        dst.control_mode = ns.control_mode;
        dst.teleop_local_planner = i32::from(ns.teleop_local_planner);
        dst.lifecycle_state = ns.lifecycle_state;
        write_fixed(&mut dst.active_task_id, &ns.active_task_id);
        write_fixed(&mut dst.active_request_id, &ns.active_request_id);
        dst.goal_epoch = ns.goal_epoch;
        write_fixed(&mut dst.map_id, &ns.map_id);
        dst.map_content_epoch = ns.map_content_epoch;
        dst.planning_state = ns.planning_state;
        dst.execution_state = ns.execution_state;
        dst.recovery_state = ns.recovery_state;
        dst.progress = ns.progress;
        write_fixed(&mut dst.authority, &ns.authority);
        write_fixed(&mut dst.hold_reason, &ns.hold_reason);
        write_fixed(&mut dst.failure_code, &ns.failure_code);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_operator_motion_status(
    handle: *mut c_void,
    max_age_ms: u32,
    state: *mut COperatorMotionStatus,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((os, _, _)) = c.op_status_sub.take_latest()? {
            st.latest_op_status = Some((os, Instant::now()));
        }
        let Some((ref os, recv_at)) = st.latest_op_status else {
            return Ok(0);
        };
        let age_ms = recv_at.elapsed().as_secs_f64() * 1000.0;
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&os.header.stamp).max(1.0);
        write_fixed(&mut dst.active_source_id, &os.active_source_id);
        dst.active_source_epoch = os.active_source_epoch;
        dst.has_active_authority = i32::from(os.has_active_authority);
        dst.holding = i32::from(os.holding);
        dst.has_active_sample = i32::from(os.has_active_sample);
        dst.last_sample_sequence = os.last_sample_sequence;
        dst.admitted_sequence = os.admitted_sequence;
        dst.final_output_sequence = os.final_output_sequence;
        write_fixed(&mut dst.authority_reason, &os.authority_reason);
        write_fixed(&mut dst.input_gate_reason, &os.input_gate_reason);
        dst.received_age_ms = age_ms;
        dst.fresh = i32::from(age_ms <= max_age_ms as f64);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_navigation_goal_status(
    handle: *mut c_void,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_queue.pop_front() else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, &gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_goal_status(
    handle: *mut c_void,
    request_id: *const c_char,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let key = opt_cstr(request_id);
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_by_req.get(&key) else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_task_status(
    handle: *mut c_void,
    task_id: *const c_char,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let key = opt_cstr(task_id);
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_by_task.get(&key) else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_inspection_task_event(
    handle: *mut c_void,
    event: *mut CInspectionTaskEvent,
) -> c_int {
    with_handle(handle, |c| {
        if event.is_null() {
            return Err("event pointer is null".to_owned());
        }
        let Some((ev, _)) = c.insp_event_sub.take()? else {
            return Ok(0);
        };
        let dst = &mut *event;
        dst.timestamp_s = stamp_to_s(&ev.header.stamp);
        write_fixed(&mut dst.frame_id, &ev.header.frame_id);
        write_fixed(&mut dst.boot_id, &ev.boot_id);
        dst.event_sequence = ev.event_sequence;
        dst.kind = ev.kind;
        write_fixed(&mut dst.task_id, &ev.task_id);
        write_fixed(&mut dst.request_id, &ev.request_id);
        dst.state = ev.state;
        write_fixed(&mut dst.map_id, &ev.map_id);
        dst.map_content_epoch = ev.map_content_epoch;
        write_fixed(&mut dst.route_id, &ev.route_id);
        dst.route_revision = ev.route_revision;
        dst.point_index = ev.point_index;
        dst.point_count = ev.point_count;
        dst.loop_index = ev.loop_index;
        dst.retry_count = ev.retry_count;
        write_fixed(&mut dst.action, &ev.action);
        write_fixed(&mut dst.action_request_id, &ev.action_request_id);
        write_fixed(&mut dst.evidence_id, &ev.evidence_id);
        write_fixed(&mut dst.reason, &ev.reason);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_exploration_run_event(
    handle: *mut c_void,
    event: *mut CExplorationRunEvent,
) -> c_int {
    with_handle(handle, |c| {
        if event.is_null() {
            return Err("event pointer is null".to_owned());
        }
        let Some((ev, _)) = c.exp_event_sub.take()? else {
            return Ok(0);
        };
        let dst = &mut *event;
        dst.timestamp_s = ev.timestamp_s;
        write_fixed(&mut dst.frame_id, &ev.frame_id);
        write_fixed(&mut dst.boot_id, &ev.boot_id);
        dst.event_sequence = ev.event_sequence;
        dst.kind = ev.kind;
        write_fixed(&mut dst.exploration_run_id, &ev.exploration_run_id);
        write_fixed(&mut dst.start_request_id, &ev.start_request_id);
        write_fixed(&mut dst.command_request_id, &ev.command_request_id);
        write_fixed(&mut dst.product_session_id, &ev.product_session_id);
        dst.state = ev.state;
        write_fixed(&mut dst.route, &ev.route);
        write_fixed(&mut dst.map_id, &ev.map_id);
        dst.map_content_epoch = ev.map_content_epoch;
        write_fixed(&mut dst.reason, &ev.reason);
        dst.motion_stop_confirmed = i32::from(ev.motion_stop_confirmed);
        write_fixed(&mut dst.motion_stop_reason, &ev.motion_stop_reason);
        Ok(1)
    })
}

unsafe fn take_path_impl(
    c: &NavClientHandle,
    is_global: bool,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> Result<c_int, String> {
    if header.is_null() {
        return Err("header pointer is null".to_owned());
    }
    let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
    let sub = if is_global {
        &c.global_path_sub
    } else {
        &c.local_path_sub
    };
    // Keep a probed snapshot intact during the follow-up copy call so newly arriving
    // paths cannot change point_count between probe and copy.
    let has_pending = if is_global {
        st.pending_global_path.is_some()
    } else {
        st.pending_local_path.is_some()
    };
    if !has_pending || points.is_null() {
        if let Some((p, _, drained)) = sub.take_latest()? {
            st.seq += drained as u64;
            let seq = st.seq;
            if is_global {
                st.pending_global_path = Some((seq, p));
            } else {
                st.pending_local_path = Some((seq, p));
            }
        }
    }
    let slot = if is_global {
        &mut st.pending_global_path
    } else {
        &mut st.pending_local_path
    };
    let Some((seq, ref path)) = *slot else {
        return Ok(0);
    };
    let dst = &mut *header;
    dst.timestamp_s = stamp_to_s(&path.header.stamp);
    write_fixed(&mut dst.frame_id, &path.header.frame_id);
    dst.receive_sequence = seq;
    dst.point_count = path.poses.len() as u64;

    if path.poses.is_empty() {
        *slot = None;
        return Ok(1);
    }
    if points.is_null() || (point_capacity as usize) < path.poses.len() {
        return Ok(2);
    }
    let out = slice::from_raw_parts_mut(points, path.poses.len());
    for (dp, sp) in out.iter_mut().zip(path.poses.iter()) {
        *dp = CPathPoint {
            x: sp.pose.position.x,
            y: sp.pose.position.y,
            z: sp.pose.position.z,
        };
    }
    *slot = None;
    Ok(1)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_global_path(
    handle: *mut c_void,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        take_path_impl(c, true, header, points, point_capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_local_path(
    handle: *mut c_void,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        take_path_impl(c, false, header, points, point_capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_traversability_grid(
    handle: *mut c_void,
    header: *mut CTraversabilityGridHeader,
    cells: *mut u8,
    cell_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        if header.is_null() {
            return Err("header pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.pending_trav.is_none() || cells.is_null() {
            if let Some((g, _, drained)) = c.trav_sub.take_latest()? {
                if g.data.len() <= TRAVERSABILITY_MAX_CELLS {
                    st.seq += drained as u64;
                    st.pending_trav = Some((st.seq, g));
                }
            }
        }
        let Some((seq, ref g)) = st.pending_trav else {
            return Ok(0);
        };
        let count = g.data.len();
        let dst = &mut *header;
        dst.timestamp_s = stamp_to_s(&g.header.stamp);
        write_fixed(&mut dst.frame_id, &g.header.frame_id);
        dst.receive_sequence = seq;
        dst.reset_epoch = 0;
        dst.width = g.info.width;
        dst.height = g.info.height;
        dst.resolution = g.info.resolution;
        dst.origin_x = g.info.origin.position.x;
        dst.origin_y = g.info.origin.position.y;
        dst.origin_z = g.info.origin.position.z;
        dst.yaw = yaw_from_quat(&g.info.origin.orientation);
        dst.cell_count = count as u64;

        if cells.is_null() || (cell_capacity as usize) < count {
            return Ok(2);
        }
        if count > 0 {
            ptr::copy_nonoverlapping(g.data.as_ptr().cast::<u8>(), cells, count);
        }
        st.pending_trav = None;
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_joint_state(
    handle: *mut c_void,
    state: *mut CJointState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let Some((js, _, _)) = c.joint_sub.take_latest()? else {
            return Ok(0);
        };
        let n = js
            .names
            .len()
            .min(js.position.len())
            .min(JOINT_STATE_MAX_JOINTS);
        if n == 0 {
            return Ok(0);
        }
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&js.header.stamp);
        write_fixed(&mut dst.robot_model, &js.robot_model);
        dst.joint_count = n as u32;
        for i in 0..n {
            write_fixed(&mut dst.names[i], &js.names[i]);
            dst.position[i] = js.position[i];
            dst.velocity[i] = js.velocity.get(i).copied().unwrap_or(0.0);
            dst.effort[i] = js.effort.get(i).copied().unwrap_or(0.0);
        }
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_map_scene(
    handle: *mut c_void,
    header: *mut CMapSceneHeader,
    buffers: *const CMapSceneBuffers,
) -> c_int {
    with_handle(handle, |c| {
        if header.is_null() {
            return Err("header pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.pending_scene.is_none() || buffers.is_null() {
            if let Some((sc, _, drained)) = c.map_scene_sub.take_latest()? {
                let drained_u64 = drained as u64;
                st.scene_health.received_samples += drained_u64;
                st.scene_health.valid_samples += drained_u64;
                let prior_pending = u64::from(st.pending_scene.is_some());
                st.scene_health.replaced_samples += prior_pending + drained_u64.saturating_sub(1);
                st.seq += drained_u64;
                st.scene_health.last_receive_sequence = st.seq;
                st.scene_health.last_generation = sc.generation;
                st.scene_health.last_sample_timestamp_s = stamp_to_s(&sc.header.stamp);
                st.scene_health.pending = 1;
                st.pending_scene = Some((st.seq, sc));
            }
        }
        let Some((seq, ref sc)) = st.pending_scene else {
            return Ok(0);
        };

        let live_layout = cloud_xyzi_layout(&sc.live_cloud.cloud);
        let voxel_layout = cloud_xyzi_layout(&sc.voxel_cloud.cloud);
        let accum_layout = cloud_xyzi_layout(&sc.accumulated_cloud.cloud);
        let live_count = live_layout.as_ref().map_or(0, |l| l.count);
        let voxel_count = voxel_layout.as_ref().map_or(0, |l| l.count);
        let accum_count = accum_layout.as_ref().map_or(0, |l| l.count);

        let dst = &mut *header;
        dst.timestamp_s = stamp_to_s(&sc.header.stamp);
        write_fixed(&mut dst.frame_id, &sc.header.frame_id);
        write_fixed(&mut dst.producer_boot_id, &sc.producer_boot_id);
        dst.receive_sequence = seq;
        dst.reset_epoch = sc.reset_epoch;
        dst.observation_sequence = sc.observation_sequence;
        dst.generation = sc.generation;
        dst.live = i32::from(sc.live);
        dst.sensor_x = sc.map_sensor.position.x;
        dst.sensor_y = sc.map_sensor.position.y;
        dst.sensor_z = sc.map_sensor.position.z;
        dst.sensor_qx = sc.map_sensor.orientation.x;
        dst.sensor_qy = sc.map_sensor.orientation.y;
        dst.sensor_qz = sc.map_sensor.orientation.z;
        dst.sensor_qw = sc.map_sensor.orientation.w;
        dst.live_point_count = live_count as u64;
        dst.voxel_point_count = voxel_count as u64;
        dst.accumulated_point_count = accum_count as u64;
        dst.occupancy = grid_header_from_msg(&sc.occupancy);
        dst.elevation = grid_header_from_msg(&sc.elevation);
        dst.esdf = grid_header_from_msg(&sc.esdf);
        dst.surface_projection = grid_header_from_msg(&sc.surface_projection);
        dst.ground_height = grid_header_from_msg(&sc.ground_height);
        dst.ground_roughness = grid_header_from_msg(&sc.ground_roughness);
        dst.ground_support = grid_header_from_msg(&sc.ground_support);
        dst.payload_bytes = ((live_count + voxel_count + accum_count) * 16
            + (dst.occupancy.cell_count
                + dst.elevation.cell_count
                + dst.esdf.cell_count
                + dst.surface_projection.cell_count
                + dst.ground_height.cell_count
                + dst.ground_roughness.cell_count
                + dst.ground_support.cell_count) as usize
                * 4) as u64;

        let needs_buffers = dst.payload_bytes > 0;
        if !needs_buffers {
            st.pending_scene = None;
            st.scene_health.pending = 0;
            return Ok(1);
        }
        if buffers.is_null() {
            return Ok(2);
        }
        let b = &*buffers;
        let fits = (live_count == 0
            || (!b.live_points.is_null() && b.live_point_capacity as usize >= live_count))
            && (voxel_count == 0
                || (!b.voxel_points.is_null()
                    && b.voxel_point_capacity as usize >= voxel_count))
            && (accum_count == 0
                || (!b.accumulated_points.is_null()
                    && b.accumulated_point_capacity as usize >= accum_count))
            && (dst.occupancy.cell_count == 0
                || (!b.occupancy_cells.is_null()
                    && b.occupancy_cell_capacity >= dst.occupancy.cell_count))
            && (dst.elevation.cell_count == 0
                || (!b.elevation_cells.is_null()
                    && b.elevation_cell_capacity >= dst.elevation.cell_count))
            && (dst.esdf.cell_count == 0
                || (!b.esdf_cells.is_null() && b.esdf_cell_capacity >= dst.esdf.cell_count))
            && (dst.surface_projection.cell_count == 0
                || (!b.surface_projection_cells.is_null()
                    && b.surface_projection_cell_capacity >= dst.surface_projection.cell_count))
            && (dst.ground_height.cell_count == 0
                || (!b.ground_height_cells.is_null()
                    && b.ground_height_cell_capacity >= dst.ground_height.cell_count))
            && (dst.ground_roughness.cell_count == 0
                || (!b.ground_roughness_cells.is_null()
                    && b.ground_roughness_cell_capacity >= dst.ground_roughness.cell_count))
            && (dst.ground_support.cell_count == 0
                || (!b.ground_support_cells.is_null()
                    && b.ground_support_cell_capacity >= dst.ground_support.cell_count));
        if !fits {
            st.scene_health.consumer_buffer_retries += 1;
            return Ok(2);
        }

        if let Some(ref layout) = live_layout {
            write_cloud_xyzi(&sc.live_cloud.cloud, layout, b.live_points);
        }
        if let Some(ref layout) = voxel_layout {
            write_cloud_xyzi(&sc.voxel_cloud.cloud, layout, b.voxel_points);
        }
        if let Some(ref layout) = accum_layout {
            write_cloud_xyzi(&sc.accumulated_cloud.cloud, layout, b.accumulated_points);
        }
        let copy_grid = |src: &[f32], dst_ptr: *mut f32, cnt: u64| {
            let n = (cnt as usize).min(src.len());
            if n > 0 && !dst_ptr.is_null() {
                ptr::copy_nonoverlapping(src.as_ptr(), dst_ptr, n);
            }
        };
        copy_grid(&sc.occupancy.data, b.occupancy_cells, dst.occupancy.cell_count);
        copy_grid(&sc.elevation.data, b.elevation_cells, dst.elevation.cell_count);
        copy_grid(&sc.esdf.data, b.esdf_cells, dst.esdf.cell_count);
        copy_grid(
            &sc.surface_projection.data,
            b.surface_projection_cells,
            dst.surface_projection.cell_count,
        );
        copy_grid(
            &sc.ground_height.data,
            b.ground_height_cells,
            dst.ground_height.cell_count,
        );
        copy_grid(
            &sc.ground_roughness.data,
            b.ground_roughness_cells,
            dst.ground_roughness.cell_count,
        );
        copy_grid(
            &sc.ground_support.data,
            b.ground_support_cells,
            dst.ground_support.cell_count,
        );

        st.pending_scene = None;
        st.scene_health.pending = 0;
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_map_scene_health(
    handle: *mut c_void,
    health: *mut CMapSceneHealth,
) -> c_int {
    with_handle(handle, |c| {
        if health.is_null() {
            return Err("health pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ms, _, drained)) = c.map_state_sub.take_latest()? {
            let drained_u64 = drained as u64;
            st.scene_health.state_received_samples += drained_u64;
            st.scene_health.state_valid_samples += drained_u64;
            st.scene_health.state_timestamp_s = stamp_to_s(&ms.header.stamp);
            write_fixed(&mut st.scene_health.state_producer_boot_id, &ms.producer_boot_id);
            st.scene_health.state_received = 1;
            st.scene_health.state_running = i32::from(ms.running);
            st.scene_health.state_live = i32::from(ms.live);
            st.scene_health.state_required_publications_ready =
                i32::from(ms.required_publications_ready);
            st.scene_health.state_current_generation_published =
                i32::from(ms.current_generation_published);
            st.scene_health.state_capacity_limited = i32::from(ms.capacity_limited);
            st.scene_health.state_reset_epoch = ms.reset_epoch;
            st.scene_health.state_observation_sequence = ms.observation_sequence;
            st.scene_health.state_generation = ms.generation;
            st.scene_health.state_scene_published_generation = ms.scene_published_generation;
            let err_str = if !ms.engine_error.is_empty() {
                &ms.engine_error
            } else if !ms.input_error.is_empty() {
                &ms.input_error
            } else {
                &ms.output_error
            };
            write_fixed(&mut st.scene_health.state_error, err_str);
        }
        *health = st.scene_health;
        Ok(0)
    })
}

#[cfg(test)]
mod tests {
    use super::super::demux::RpcDemux;
    use std::sync::Mutex;
    use std::time::Duration;
    use std::sync::{mpsc, Arc};
    use std::thread;

    #[test]
    fn rpc_demux_concurrent_no_steal() {
        let demux = Arc::new(RpcDemux::<(String, u32)>::default());
        let (tx, rx) = mpsc::channel::<(String, u32)>();
        let _keep_tx = tx.clone();
        let rx = Arc::new(Mutex::new(rx));

        // Deliver replies in reverse order after a brief delay so the first thread
        // to claim reader receives replies belonging to other concurrent callers.
        let producer = thread::spawn(move || {
            thread::sleep(Duration::from_millis(30));
            for i in (0..4u32).rev() {
                tx.send((format!("req-{i}"), i * 10)).unwrap();
            }
        });

        let mut handles = Vec::new();
        for i in 0..4u32 {
            let d = Arc::clone(&demux);
            let r = Arc::clone(&rx);
            handles.push(thread::spawn(move || {
                let req_id = format!("req-{i}");
                let res = d
                    .exchange(
                        &req_id,
                        Duration::from_secs(2),
                        Duration::from_millis(100),
                        Duration::from_millis(20),
                        || Ok(()),
                        |w| {
                            let guard = r.lock().unwrap();
                            match guard.recv_timeout(w) {
                                Ok(v) => Ok(Some(v)),
                                Err(mpsc::RecvTimeoutError::Timeout) => Ok(None),
                                Err(e) => Err(e.to_string()),
                            }
                        },
                        || {
                            let guard = r.lock().unwrap();
                            match guard.try_recv() {
                                Ok(v) => Ok(Some(v)),
                                Err(mpsc::TryRecvError::Empty) => Ok(None),
                                Err(e) => Err(e.to_string()),
                            }
                        },
                        |item| item.0.as_str(),
                        format!("timeout {req_id}"),
                    )
                    .expect("expected matching demuxed reply");
                assert_eq!(res.0, req_id);
                assert_eq!(res.1, i * 10);
            }));
        }

        producer.join().unwrap();
        for h in handles {
            h.join().unwrap();
        }
    }
}
