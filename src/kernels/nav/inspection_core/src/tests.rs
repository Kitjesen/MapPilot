use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;

use crate::executor::{
    reconcile_task_event_after_restart, Executor, TaskEventOutbox, ACTION_TIMEOUT_S,
    OUTBOX_DEFAULT_CAPACITY, SETTLING_TIMEOUT_S,
};
use crate::store::{
    route_list_to_json, route_to_json, run_status_to_json, task_event_to_json, CheckpointLoadState,
    Store,
};
use crate::types::{
    validate_route, validate_task_event, ArrivalSample, FailurePolicy, OutboxRecordResult, Point,
    Route, RunState, RunStatus, TaskEvent, TaskEventKind,
};

static DIR_COUNTER: AtomicU64 = AtomicU64::new(1);

fn temp_dir(name: &str) -> PathBuf {
    let id = DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let dir = std::env::temp_dir().join(format!("lt_insp_rs_{name}_{pid}_{id}"));
    let _ = fs::remove_dir_all(&dir);
    dir
}

fn make_route() -> Route {
    Route {
        id: b"north_loop".to_vec(),
        name: b"North loop".to_vec(),
        map_id: b"factory".to_vec(),
        map_content_epoch: 7,
        revision: 3,
        loop_mode: b"once".to_vec(),
        loop_count: 2,
        loop_interval_s: 0.0,
        default_speed_mps: 0.0,
        failure_policy: FailurePolicy::Retry as i32,
        max_retries: 1,
        points: vec![
            Point {
                id: b"camera_a".to_vec(),
                x_m: 1.0,
                y_m: 2.0,
                dwell_s: 1.5,
                ..Default::default()
            },
            Point {
                id: b"camera_b".to_vec(),
                x_m: 4.0,
                y_m: 5.0,
                ..Default::default()
            },
        ],
    }
}

fn make_event(seq: u64, state: RunState) -> TaskEvent {
    TaskEvent {
        sequence: seq,
        timestamp_s: 100.0 + seq as f64,
        kind: TaskEventKind::StateChanged as i32,
        request_id: b"request-start-42".to_vec(),
        status: RunStatus {
            state: state as i32,
            task_id: b"inspection-task-42".to_vec(),
            request_id: b"request-start-42".to_vec(),
            map_id: b"factory".to_vec(),
            map_content_epoch: 7,
            route_id: b"north_loop".to_vec(),
            route_revision: 3,
            point_index: 1,
            point_count: 2,
            loop_index: 1,
            retry_count: 1,
            action: b"capture:overview".to_vec(),
            action_request_id: b"inspection-task-42-action-1".to_vec(),
            evidence_id: b"evidence-42".to_vec(),
            phase_started_at_s: 90.25,
            stable_since_s: 91.5,
            deadline_s: 120.75,
            reason: b"line one\tline two\nquoted=\"yes\" path=\\safe".to_vec(),
        },
    }
}

fn plan_and_reach(ex: &mut Executor, now_s: f64) {
    assert!(ex.pending_goal().is_some());
    assert!(ex.on_planning_started(now_s - 0.2));
    assert!(ex.on_plan_ready(now_s - 0.1));
    assert_eq!(ex.status().state, RunState::Navigating as i32);
    ex.on_goal_reached(now_s);
    assert_eq!(ex.status().state, RunState::Settling as i32);
}

fn feed_settled(ex: &mut Executor, start_s: f64) {
    assert!(ex.on_arrival_sample(
        ArrivalSample {
            sample_time_s: start_s,
            linear_speed_mps: 0.01,
            angular_speed_radps: 0.02,
        },
        start_s,
    ));
    assert!(ex.on_arrival_sample(
        ArrivalSample {
            sample_time_s: start_s + 0.25,
            linear_speed_mps: 0.01,
            angular_speed_radps: 0.02,
        },
        start_s + 0.25,
    ));
    assert_eq!(ex.status().state, RunState::Settling as i32);
    assert!(ex.on_arrival_sample(
        ArrivalSample {
            sample_time_s: start_s + 0.50,
            linear_speed_mps: 0.01,
            angular_speed_radps: 0.02,
        },
        start_s + 0.50,
    ));
    assert_eq!(ex.status().state, RunState::Dwelling as i32);
}

fn as_utf8(bytes: &[u8]) -> &str {
    std::str::from_utf8(bytes).expect("utf-8 json")
}

#[test]
fn route_validation_rules() {
    let mut r = make_route();
    assert!(validate_route(&r).ok);
    assert_eq!(validate_route(&r).enabled_points, 2);

    r.points[0].action = b"capture:bin_full".to_vec();
    assert!(validate_route(&r).ok);

    r.points[0].action = vec![b'a'; 129];
    assert_eq!(validate_route(&r).reason, "invalid_point_action");

    r.points[0].action = b"capture\nunsafe".to_vec();
    assert_eq!(validate_route(&r).reason, "invalid_point_action");

    r.points[0].action = b"../../capture".to_vec();
    assert_eq!(validate_route(&r).reason, "invalid_point_action");

    let mut r2 = make_route();
    r2.loop_interval_s = -1.0;
    assert_eq!(validate_route(&r2).reason, "invalid_loop_interval");
    r2.loop_interval_s = f64::INFINITY;
    assert_eq!(validate_route(&r2).reason, "invalid_loop_interval");
    r2.loop_interval_s = f64::NAN;
    assert_eq!(validate_route(&r2).reason, "invalid_loop_interval");
}

#[test]
fn store_crud_legacy_and_json() {
    let root = temp_dir("store_crud");
    let store = Store::new(root.clone());

    let mut route = make_route();
    route.revision = 1;
    route.loop_interval_s = 42.125;
    assert!(store.put(&route).ok);
    assert!(!store.put(&route).ok);

    let mut updated = route.clone();
    updated.revision = 2;
    assert!(store.put(&updated).ok);

    let loaded = store.get(b"factory", b"north_loop").expect("route");
    assert_eq!(loaded.revision, 2);
    assert_eq!(loaded.points.len(), 2);
    assert_eq!(loaded.loop_interval_s, 42.125);
    assert!(as_utf8(&route_to_json(&loaded)).contains("\"loop_interval_s\":42.125"));

    let list = store.list(b"factory");
    assert_eq!(list.len(), 1);
    assert!(as_utf8(&route_list_to_json(&list))
        .contains("\"schema_version\":\"nav.inspection.route-list.v1\""));

    // Legacy 9-field R line without loop_interval_s/loop_mode/default_speed_mps and 13-field P lines must load cleanly.
    let path = store.route_path("factory", "north_loop");
    let raw = fs::read_to_string(&path).unwrap();
    let mut lines = raw.lines();
    let header = lines.next().unwrap();
    let rline = lines.next().unwrap();
    let rline_legacy = rline.split('\t').take(9).collect::<Vec<_>>().join("\t");
    let rest: Vec<String> = lines
        .map(|l| l.split('\t').take(13).collect::<Vec<_>>().join("\t"))
        .collect();
    let rewritten = format!("{header}\n{rline_legacy}\n{}\n", rest.join("\n"));
    fs::write(&path, rewritten).unwrap();

    let legacy = store.get(b"factory", b"north_loop").expect("legacy route");
    assert_eq!(legacy.loop_interval_s, 0.0);
    assert_eq!(legacy.loop_mode, b"once");
    assert_eq!(legacy.default_speed_mps, 0.0);
    assert_eq!(legacy.points.len(), 2);
    assert!(!legacy.points[0].pass_through);

    assert!(as_utf8(&store.status_json()).contains("\"state\":\"idle\""));
    let mut st = RunStatus {
        state: RunState::Navigating as i32,
        route_id: b"north_loop".to_vec(),
        phase_started_at_s: 12.5,
        ..Default::default()
    };
    st.stable_since_s = 12.75;
    let mut status_bytes = run_status_to_json(&st);
    status_bytes.push(b'\n');
    fs::write(root.join("run_status.json"), &status_bytes).unwrap();
    let sj = store.status_json();
    assert!(as_utf8(&sj).contains("\"state\":\"navigating\""));
    assert!(as_utf8(&sj).contains("\"phase_started_at\":12.5"));

    assert!(store.delete(b"factory", b"north_loop").ok);
    assert!(store.get(b"factory", b"north_loop").is_none());
    let _ = fs::remove_dir_all(&root);
}

#[test]
fn concurrent_route_put_single_winner() {
    let root = temp_dir("concurrent_put");
    let s1 = Store::new(root.clone());
    let s2 = Store::new(root.clone());

    let mut initial = make_route();
    initial.revision = 1;
    assert!(s1.put(&initial).ok);

    let mut u1 = initial.clone();
    u1.revision = 2;
    u1.name = b"first-writer".to_vec();
    let mut u2 = initial.clone();
    u2.revision = 2;
    u2.name = b"second-writer".to_vec();

    let t1 = thread::spawn(move || s1.put(&u1));
    let t2 = thread::spawn(move || s2.put(&u2));
    let r1 = t1.join().unwrap();
    let r2 = t2.join().unwrap();
    assert_ne!(r1.ok, r2.ok);

    let loaded = Store::new(root.clone())
        .get(b"factory", b"north_loop")
        .unwrap();
    assert_eq!(loaded.revision, 2);
    assert!(loaded.name == b"first-writer" || loaded.name == b"second-writer");
    let _ = fs::remove_dir_all(&root);
}

#[test]
fn checkpoint_persistence_embedded_null_legacy_and_corruption() {
    let root = temp_dir("checkpoint");
    let store = Store::new(root.clone());
    assert_eq!(
        store.load_task_event_checkpoint().state,
        CheckpointLoadState::NotFound
    );

    let first = make_event(1, RunState::Planning);
    assert!(store.put_task_event_checkpoint(&first).ok);
    let loaded = store.load_task_event_checkpoint();
    assert_eq!(loaded.state, CheckpointLoadState::Loaded);
    assert_eq!(loaded.event.unwrap(), first);
    assert_eq!(
        store.put_task_event_checkpoint(&first).reason,
        "checkpoint_unchanged"
    );

    let mut embedded_null = first.clone();
    embedded_null.status.reason.push(0u8);
    assert_eq!(
        store.put_task_event_checkpoint(&embedded_null).reason,
        "checkpoint_invalid:event_reason_invalid"
    );

    let mut conflict = first.clone();
    conflict.status.reason = b"different".to_vec();
    assert_eq!(
        store.put_task_event_checkpoint(&conflict).reason,
        "checkpoint_sequence_conflict"
    );

    let gap = make_event(3, RunState::Navigating);
    assert_eq!(
        store.put_task_event_checkpoint(&gap).reason,
        "checkpoint_sequence_gap"
    );

    let second = make_event(2, RunState::Navigating);
    assert!(store.put_task_event_checkpoint(&second).ok);
    assert_eq!(
        store.put_task_event_checkpoint(&first).reason,
        "checkpoint_sequence_regression"
    );

    // Legacy 24-field payload with run_id + point_id still loads.
    let cp_path = store.task_event_checkpoint_path();
    let modern = fs::read_to_string(&cp_path).unwrap();
    let legacy = modern
        .replace(
            "\ncommand_request_id\t",
            "\nrun_id\t72756e2d31\ncommand_request_id\t",
        )
        .replace("\naction\t", "\npoint_id\t70742d31\naction\t");
    fs::write(&cp_path, &legacy).unwrap();
    let loaded_legacy = store.load_task_event_checkpoint();
    assert_eq!(loaded_legacy.state, CheckpointLoadState::Loaded);
    assert_eq!(loaded_legacy.event.unwrap(), second);

    // Corrupting bytes fails closed.
    let mut bytes = fs::read(&cp_path).unwrap();
    bytes[8] = b'X';
    fs::write(&cp_path, &bytes).unwrap();
    assert_eq!(
        store.load_task_event_checkpoint().state,
        CheckpointLoadState::Corrupt
    );
    assert!(!store.put_task_event_checkpoint(&make_event(3, RunState::Navigating)).ok);

    let _ = fs::remove_dir_all(&root);
}

#[test]
fn executor_full_lifecycle_and_action_handshake() {
    let mut route = make_route();
    route.loop_count = 1;
    route.points.truncate(1);
    route.points[0].dwell_s = 0.25;
    route.points[0].action = b"capture:bin_full".to_vec();

    let mut ex = Executor::new();
    assert!(ex
        .start(
            route,
            b"run-action".to_vec(),
            b"req-start".to_vec(),
            b"factory",
            7,
            0.0,
        )
        .is_ok());
    plan_and_reach(&mut ex, 1.0);
    assert_eq!(ex.status().deadline_s, 1.0 + SETTLING_TIMEOUT_S);
    feed_settled(&mut ex, 1.1);
    ex.tick(1.84);
    assert_eq!(ex.status().state, RunState::Dwelling as i32);
    ex.tick(1.85);
    assert_eq!(ex.status().state, RunState::ActionPending as i32);

    let req = ex.pending_action().expect("pending action");
    assert_eq!(req.action, b"capture:bin_full");
    assert!(!ex.on_action_started(b"wrong", 1.9));
    assert!(!ex.on_action_result(&req.request_id, true, b"evidence-1", b"", 1.9));
    assert!(ex.on_action_started(&req.request_id, 1.9));
    assert!(ex.pending_action().is_none());
    assert_eq!(ex.status().deadline_s, 1.9 + ACTION_TIMEOUT_S);
    assert!(ex.on_action_result(&req.request_id, true, b"evidence-1", b"", 2.0));
    assert!(ex.route_completion_pending());
    assert!(ex.commit_route_completion(2.5));
    assert_eq!(ex.status().state, RunState::Succeeded as i32);
    assert_eq!(ex.status().evidence_id, b"evidence-1");

    let events = ex.take_task_events();
    assert!(as_utf8(&task_event_to_json(events.last().unwrap())).contains("\"state\":\"succeeded\""));
}

#[test]
fn executor_loop_interval_pause_and_restart() {
    let mut route = make_route();
    route.points.truncate(1);
    route.points[0].dwell_s = 0.0;
    route.loop_interval_s = 10.0;

    let mut ex = Executor::new();
    assert!(ex
        .start(
            route.clone(),
            b"task-int".to_vec(),
            b"req-int".to_vec(),
            b"factory",
            7,
            1.0,
        )
        .is_ok());
    plan_and_reach(&mut ex, 2.0);
    feed_settled(&mut ex, 2.1);
    ex.tick(2.7);
    assert_eq!(ex.status().state, RunState::WaitingNextLoop as i32);
    let deadline = ex.status().deadline_s;
    assert!((deadline - 12.7).abs() < 1e-9);

    assert!(ex.request_pause(b"operator_pause", b"req-pause", deadline - 8.0));
    assert!(ex.commit_pause(deadline - 7.8));
    ex.tick(100.0);
    assert_eq!(ex.status().state, RunState::Paused as i32);
    assert!(ex.resume(b"factory", 7, 200.0, b"req-resume"));
    assert_eq!(ex.status().state, RunState::WaitingNextLoop as i32);
    assert_eq!(ex.status().deadline_s, 208.0);

    let cp = ex.take_task_events().pop().unwrap();
    let mut restored = Executor::new();
    let rec = restored.restore(route, &cp, 1000.0);
    assert!(rec.ok);
    assert_eq!(
        restored.status().reason,
        b"restart_loop_wait_resume_required"
    );
    assert!(restored.resume(b"factory", 7, 2000.0, b"req-resume-2"));
    assert_eq!(restored.status().deadline_s, 2010.0);
}

#[test]
fn outbox_ordering_retry_and_backpressure() {
    let mut outbox = TaskEventOutbox::new(b"boot-1".to_vec(), 2).unwrap();
    assert!(outbox.initialize_next_sequence(41));
    assert!(!outbox.initialize_next_sequence(40));
    assert_eq!(
        outbox.record(&make_event(40, RunState::Planning)),
        OutboxRecordResult::OutOfOrder
    );
    assert_eq!(
        outbox.record(&make_event(41, RunState::Planning)),
        OutboxRecordResult::Accepted
    );
    assert_eq!(
        outbox.record(&make_event(42, RunState::Navigating)),
        OutboxRecordResult::Accepted
    );
    assert_eq!(
        outbox.record(&make_event(43, RunState::Settling)),
        OutboxRecordResult::Backpressure
    );
    assert_eq!(outbox.flush(32, |_| false), 0);
    assert_eq!(outbox.diagnostics().delivery_failures, 1);
    let mut seen = Vec::new();
    assert_eq!(
        outbox.flush(32, |env| {
            seen.push((env.boot_id.clone(), env.sequence));
            true
        }),
        2
    );
    assert_eq!(
        seen,
        vec![(b"boot-1".to_vec(), 41), (b"boot-1".to_vec(), 42)]
    );
    assert_eq!(outbox.diagnostics().pending, 0);
    assert_eq!(OUTBOX_DEFAULT_CAPACITY, 1024);
}

#[test]
fn reconcile_terminal_and_cancelling() {
    let mut ev = make_event(5, RunState::Cancelling);
    assert!(validate_task_event(&ev).ok);
    let rec = reconcile_task_event_after_restart(&ev, 500.0);
    assert!(rec.ok && rec.synthesized_transition && !rec.replayed_terminal);
    assert_eq!(rec.event.sequence, 6);
    assert_eq!(rec.event.status.state, RunState::Cancelled as i32);
    assert_eq!(rec.event.status.reason, b"cancelled_after_restart");

    ev.status.state = RunState::Succeeded as i32;
    let term = reconcile_task_event_after_restart(&ev, 600.0);
    assert!(term.ok && term.replayed_terminal && !term.synthesized_transition);
    assert_eq!(term.event, ev);
}

// Synchronous leg failure during Planning transitions cleanly to Failed with the failure timestamp.
#[test]
fn planning_leg_failure_records_timestamp() {
    let mut route = make_route();
    route.failure_policy = FailurePolicy::Stop as i32;
    let mut exec = Executor::new();
    exec.start(route, b"t-leg".to_vec(), b"r-leg".to_vec(), b"factory", 7, 100.0)
        .unwrap();
    assert!(exec.on_planning_started(101.0));
    exec.on_leg_failed(b"goal_in_geofence", 123.5);
    assert_eq!(exec.status().state, RunState::Failed as i32);
    assert_eq!(exec.status().reason, b"goal_in_geofence");
    let events = exec.take_task_events();
    let fail_ev = events.last().expect("failure event");
    assert_eq!(fail_ev.status.state, RunState::Failed as i32);
    assert_eq!(fail_ev.timestamp_s, 123.5);
}

#[test]
fn route_persists_loop_mode_infinite_loop_speed_and_pass_through() {
    let root = temp_dir("p1_02_route_persist");
    let store = Store::new(root.clone());

    let mut route = make_route();
    route.id = b"patrol_pingpong".to_vec();
    route.revision = 1;
    route.loop_mode = b"ping_pong".to_vec();
    route.loop_count = 0; // infinite loop
    route.default_speed_mps = 0.65;
    route.points[0].pass_through = true;
    route.points[1].pass_through = false;

    assert!(validate_route(&route).ok);
    assert!(store.put(&route).ok);

    let loaded = store.get(b"factory", b"patrol_pingpong").expect("reloaded");
    assert_eq!(loaded.loop_mode, b"ping_pong");
    assert_eq!(loaded.loop_count, 0);
    assert!((loaded.default_speed_mps - 0.65).abs() < 1e-9);
    assert!(loaded.points[0].pass_through);
    assert!(!loaded.points[1].pass_through);

    let json = as_utf8(&route_to_json(&loaded)).to_owned();
    assert!(json.contains("\"loop_mode\":\"ping_pong\""), "json={json}");
    assert!(json.contains("\"loop_count\":0"), "json={json}");
    assert!(json.contains("\"default_speed_mps\":0.65"), "json={json}");
    assert!(json.contains("\"pass_through\":true"), "json={json}");
    assert!(json.contains("\"pass_through\":false"), "json={json}");

    // Unknown loop_mode and negative/huge default_speed_mps are rejected.
    let mut bad = route.clone();
    bad.loop_mode = b"spiral".to_vec();
    assert_eq!(validate_route(&bad).reason, "invalid_loop_mode");
    let mut bad_spd = route.clone();
    bad_spd.default_speed_mps = -0.2;
    assert_eq!(validate_route(&bad_spd).reason, "invalid_default_speed");

    let _ = fs::remove_dir_all(&root);
}
