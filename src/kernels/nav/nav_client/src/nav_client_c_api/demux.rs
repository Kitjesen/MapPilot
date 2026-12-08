use super::*;

// ============================================================================
// Concurrent RPC Reply Demultiplexer (per reply topic)
// ============================================================================

const RPC_DEMUX_MAX_REPLIES: usize = 256;
const RPC_DEMUX_TTL: Duration = Duration::from_secs(30);

struct RpcDemuxState<T> {
    reader_active: bool,
    replies: HashMap<String, (Instant, T)>,
    order: VecDeque<String>,
}

impl<T> Default for RpcDemuxState<T> {
    fn default() -> Self {
        Self {
            reader_active: false,
            replies: HashMap::new(),
            order: VecDeque::new(),
        }
    }
}

pub(super) struct RpcDemux<T> {
    inner: Mutex<RpcDemuxState<T>>,
    cv: Condvar,
}

impl<T> Default for RpcDemux<T> {
    fn default() -> Self {
        Self {
            inner: Mutex::new(RpcDemuxState::default()),
            cv: Condvar::new(),
        }
    }
}

pub(super) struct DemuxReaderGuard<'a, T> {
    demux: &'a RpcDemux<T>,
}

impl<T> Drop for DemuxReaderGuard<'_, T> {
    fn drop(&mut self) {
        let mut st = self.demux.inner.lock().unwrap_or_else(|e| e.into_inner());
        st.reader_active = false;
        self.demux.cv.notify_all();
    }
}

pub(super) enum DemuxTurn<'a, T> {
    Matched(T),
    Reader(DemuxReaderGuard<'a, T>),
    WaitAgain,
}

impl<T> RpcDemux<T> {
    fn prune_locked(st: &mut RpcDemuxState<T>, now: Instant) {
        while let Some(front) = st.order.front() {
            let expired = st
                .replies
                .get(front)
                .is_none_or(|(ts, _)| now.saturating_duration_since(*ts) > RPC_DEMUX_TTL);
            if expired {
                if let Some(k) = st.order.pop_front() {
                    st.replies.remove(&k);
                }
            } else {
                break;
            }
        }
    }

    pub(super) fn try_pop(&self, req_id: &str) -> Option<T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        st.replies.remove(req_id).map(|(_, v)| v)
    }

    pub(super) fn stash(&self, reply_id: String, reply: T) {
        if reply_id.is_empty() {
            return;
        }
        let now = Instant::now();
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, now);
        if st.replies.contains_key(&reply_id) {
            st.replies.insert(reply_id, (now, reply));
        } else {
            while st.replies.len() >= RPC_DEMUX_MAX_REPLIES {
                if let Some(old) = st.order.pop_front() {
                    st.replies.remove(&old);
                } else {
                    break;
                }
            }
            st.order.push_back(reply_id.clone());
            st.replies.insert(reply_id, (now, reply));
        }
        self.cv.notify_all();
    }

    pub(super) fn acquire_or_wait(&self, req_id: &str, max_wait: Duration) -> DemuxTurn<'_, T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        if let Some((_, reply)) = st.replies.remove(req_id) {
            return DemuxTurn::Matched(reply);
        }
        if !st.reader_active {
            st.reader_active = true;
            return DemuxTurn::Reader(DemuxReaderGuard { demux: self });
        }
        let (mut st, _) = self
            .cv
            .wait_timeout(st, max_wait.max(Duration::from_millis(1)))
            .unwrap_or_else(|e| e.into_inner());
        if let Some((_, reply)) = st.replies.remove(req_id) {
            return DemuxTurn::Matched(reply);
        }
        DemuxTurn::WaitAgain
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn exchange<PubFn, WaitFn, TakeFn, IdFn>(
        &self,
        req_id: &str,
        timeout: Duration,
        retry_interval: Duration,
        poll_slice: Duration,
        mut publish: PubFn,
        mut wait_take: WaitFn,
        mut try_take: TakeFn,
        reply_id: IdFn,
        timeout_err: String,
    ) -> Result<T, String>
    where
        PubFn: FnMut() -> Result<(), String>,
        WaitFn: FnMut(Duration) -> Result<Option<T>, String>,
        TakeFn: FnMut() -> Result<Option<T>, String>,
        IdFn: Fn(&T) -> &str,
    {
        let deadline = Instant::now() + timeout;
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            let now = Instant::now();
            if now >= next_pub {
                publish()?;
                next_pub = now + retry_interval;
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            let until_pub = next_pub
                .saturating_duration_since(Instant::now())
                .max(Duration::from_millis(1));
            let slice = poll_slice.min(remaining).min(until_pub);
            match self.acquire_or_wait(req_id, slice) {
                DemuxTurn::Matched(reply) => return Ok(reply),
                DemuxTurn::WaitAgain => {}
                DemuxTurn::Reader(_guard) => {
                    let mut matched = None;
                    if let Some(reply) = wait_take(slice)? {
                        let rid = reply_id(&reply).to_owned();
                        if rid == req_id {
                            matched = Some(reply);
                        } else {
                            self.stash(rid, reply);
                        }
                    }
                    while let Some(extra) = try_take()? {
                        let rid = reply_id(&extra).to_owned();
                        if matched.is_none() && rid == req_id {
                            matched = Some(extra);
                        } else {
                            self.stash(rid, extra);
                        }
                    }
                    if let Some(reply) = matched {
                        return Ok(reply);
                    }
                }
            }
        }
        if let Some(reply) = self.try_pop(req_id) {
            return Ok(reply);
        }
        Err(timeout_err)
    }
}


pub(super) fn fill_nav_receipt(dst: &mut CNavigationCommandReceipt, ack: &msg::NavigationCommandAck) {
    write_fixed(&mut dst.task_id, &ack.task_id);
    write_fixed(&mut dst.request_id, &ack.request_id);
    dst.accepted = i32::from(ack.accepted);
    dst.kind = ack.kind;
    write_fixed(&mut dst.reason, &ack.reason);
    dst.endpoint_timestamp_s = stamp_to_s(&ack.header.stamp);
}

pub(super) fn fill_explore_receipt(dst: &mut CExplorationCommandReceipt, ack: &msg::ExplorationCommandAck) {
    dst.accepted = i32::from(ack.accepted);
    write_fixed(&mut dst.request_id, &ack.request_id);
    write_fixed(&mut dst.exploration_run_id, &ack.exploration_run_id);
    write_fixed(&mut dst.reason, &ack.reason);
    dst.duplicate = i32::from(ack.duplicate);
}

pub(super) fn fill_op_receipt(dst: &mut COperatorMotionReceipt, ack: &msg::OperatorMotionAck) {
    dst.accepted = i32::from(ack.accepted);
    dst.action = ack.action;
    write_fixed(&mut dst.request_id, &ack.request_id);
    write_fixed(&mut dst.source_id, &ack.source_id);
    dst.source_epoch = ack.source_epoch;
    dst.source_sequence = ack.source_sequence;
    dst.accepted_sequence = ack.accepted_sequence;
    dst.final_output_sequence = ack.final_output_sequence;
    dst.endpoint_timestamp_s = stamp_to_s(&ack.header.stamp);
    write_fixed(&mut dst.reason, &ack.reason);
}

pub(super) fn fill_goal_status(dst: &mut CNavigationGoalStatus, gs: &msg::NavigationGoalStatus) {
    dst.timestamp_s = stamp_to_s(&gs.header.stamp);
    write_fixed(&mut dst.frame_id, &gs.header.frame_id);
    write_fixed(&mut dst.boot_id, &gs.boot_id);
    dst.sequence = gs.event_sequence;
    write_fixed(&mut dst.task_id, &gs.task_id);
    write_fixed(&mut dst.request_id, &gs.request_id);
    dst.state = gs.state;
    dst.goal_epoch = gs.goal_epoch;
    write_fixed(&mut dst.reason, &gs.reason);
}

pub(super) unsafe fn with_handle<F>(handle: *mut c_void, f: F) -> c_int
where
    F: FnOnce(&NavClientHandle) -> Result<c_int, String>,
{
    if handle.is_null() {
        set_last_error("null navigation client handle");
        return -1;
    }
    let client = &*(handle as *const NavClientHandle);
    match catch_unwind(AssertUnwindSafe(|| f(client))) {
        Ok(Ok(code)) => code,
        Ok(Err(e)) => {
            set_last_error(&e);
            -1
        }
        Err(_) => {
            set_last_error("panic in native navigation client");
            -1
        }
    }
}

pub(super) struct CloudXyziLayout {
    ox: usize,
    oy: usize,
    oz: usize,
    oi: Option<usize>,
    step: usize,
    pub(super) count: usize,
    packed_le_xyzi: bool,
}

pub(super) fn cloud_xyzi_layout(cloud: &msg::PointCloud2) -> Option<CloudXyziLayout> {
    let mut ox = None;
    let mut oy = None;
    let mut oz = None;
    let mut oi = None;
    for f in &cloud.fields {
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            "intensity" | "i" => oi = Some(f.offset as usize),
            _ => {}
        }
    }
    let (ox, oy, oz) = (ox?, oy?, oz?);
    let step = cloud.point_step as usize;
    if step < 12 || cloud.data.is_empty() {
        return None;
    }
    let count = (cloud.data.len() / step).min(MAP_SCENE_MAX_POINTS_PER_LAYER);
    if count == 0 {
        return None;
    }
    let packed_le_xyzi = cfg!(target_endian = "little")
        && !cloud.is_bigendian
        && step == 16
        && ox == 0
        && oy == 4
        && oz == 8
        && oi == Some(12);
    Some(CloudXyziLayout {
        ox,
        oy,
        oz,
        oi,
        step,
        count,
        packed_le_xyzi,
    })
}

/// # Safety
/// Caller must ensure `dst` points to a writable buffer of at least `layout.count` elements.
pub(super) unsafe fn write_cloud_xyzi(
    cloud: &msg::PointCloud2,
    layout: &CloudXyziLayout,
    dst: *mut CMapScenePoint,
) {
    if layout.count == 0 || dst.is_null() {
        return;
    }
    if layout.packed_le_xyzi {
        ptr::copy_nonoverlapping(
            cloud.data.as_ptr(),
            dst.cast::<u8>(),
            layout.count * std::mem::size_of::<CMapScenePoint>(),
        );
        return;
    }
    let rf = |off: usize| -> f32 {
        if off + 4 <= cloud.data.len() {
            f32::from_le_bytes([
                cloud.data[off],
                cloud.data[off + 1],
                cloud.data[off + 2],
                cloud.data[off + 3],
            ])
        } else {
            0.0
        }
    };
    let out = slice::from_raw_parts_mut(dst, layout.count);
    for (i, slot) in out.iter_mut().enumerate() {
        let base = i * layout.step;
        *slot = CMapScenePoint {
            x: rf(base + layout.ox),
            y: rf(base + layout.oy),
            z: rf(base + layout.oz),
            intensity: layout.oi.map(|o| rf(base + o)).unwrap_or(0.0),
        };
    }
}

pub(super) fn grid_header_from_msg(g: &msg::MapGrid) -> CMapSceneGridHeader {
    let count = g.data.len().min(MAP_SCENE_MAX_GRID_CELLS_PER_LAYER) as u64;
    CMapSceneGridHeader {
        width: g.info.width,
        height: g.info.height,
        resolution: g.info.resolution,
        origin_x: g.info.origin.position.x,
        origin_y: g.info.origin.position.y,
        origin_z: g.info.origin.position.z,
        origin_qx: g.info.origin.orientation.x,
        origin_qy: g.info.origin.orientation.y,
        origin_qz: g.info.origin.orientation.z,
        origin_qw: g.info.origin.orientation.w,
        cell_count: count,
    }
}

