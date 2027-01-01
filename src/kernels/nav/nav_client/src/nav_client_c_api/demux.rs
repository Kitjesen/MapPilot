use super::*;

// ============================================================================
// Concurrent RPC Reply Demultiplexer & Typed RPC Channel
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
        Self { reader_active: false, replies: HashMap::new(), order: VecDeque::new() }
    }
}

pub(super) struct RpcDemux<T> {
    inner: Mutex<RpcDemuxState<T>>,
    cv: Condvar,
}

impl<T> Default for RpcDemux<T> {
    fn default() -> Self {
        Self { inner: Mutex::new(RpcDemuxState::default()), cv: Condvar::new() }
    }
}

struct DemuxReaderGuard<'a, T>(&'a RpcDemux<T>);

impl<T> Drop for DemuxReaderGuard<'_, T> {
    fn drop(&mut self) {
        self.0.inner.lock().unwrap_or_else(|e| e.into_inner()).reader_active = false;
        self.0.cv.notify_all();
    }
}

enum DemuxTurn<'a, T> {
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
            if !expired {
                break;
            }
            if let Some(k) = st.order.pop_front() {
                st.replies.remove(&k);
            }
        }
    }

    fn try_pop(&self, req_id: &str) -> Option<T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        st.replies.remove(req_id).map(|(_, v)| v)
    }

    fn stash(&self, reply_id: String, reply: T) {
        if reply_id.is_empty() {
            return;
        }
        let now = Instant::now();
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, now);
        if !st.replies.contains_key(&reply_id) {
            while st.replies.len() >= RPC_DEMUX_MAX_REPLIES {
                let Some(old) = st.order.pop_front() else { break };
                st.replies.remove(&old);
            }
            st.order.push_back(reply_id.clone());
        }
        st.replies.insert(reply_id, (now, reply));
        self.cv.notify_all();
    }

    fn acquire_or_wait(&self, req_id: &str, max_wait: Duration) -> DemuxTurn<'_, T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        if let Some((_, reply)) = st.replies.remove(req_id) {
            return DemuxTurn::Matched(reply);
        }
        if !st.reader_active {
            st.reader_active = true;
            return DemuxTurn::Reader(DemuxReaderGuard(self));
        }
        let (mut st, _) = self
            .cv
            .wait_timeout(st, max_wait.max(Duration::from_millis(1)))
            .unwrap_or_else(|e| e.into_inner());
        match st.replies.remove(req_id) {
            Some((_, reply)) => DemuxTurn::Matched(reply),
            None => DemuxTurn::WaitAgain,
        }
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
            let until_pub = next_pub.saturating_duration_since(Instant::now()).max(Duration::from_millis(1));
            let slice = poll_slice.min(remaining).min(until_pub);
            match self.acquire_or_wait(req_id, slice) {
                DemuxTurn::Matched(reply) => return Ok(reply),
                DemuxTurn::WaitAgain => {}
                DemuxTurn::Reader(_guard) => {
                    let mut matched = None;
                    let mut route = |item: T| {
                        let rid = reply_id(&item).to_owned();
                        if matched.is_none() && rid == req_id {
                            matched = Some(item);
                        } else {
                            self.stash(rid, item);
                        }
                    };
                    if let Some(reply) = wait_take(slice)? {
                        route(reply);
                    }
                    while let Some(extra) = try_take()? {
                        route(extra);
                    }
                    if let Some(reply) = matched {
                        return Ok(reply);
                    }
                }
            }
        }
        self.try_pop(req_id).ok_or(timeout_err)
    }
}

pub(super) trait RpcRequest: Default + lingtu_zenoh_bus::CdrEncode {
    fn prepare(&mut self, boot_id: &str);
    fn req_id(&self) -> &str;
}

pub(super) trait RpcReply: lingtu_zenoh_bus::CdrDecode {
    fn reply_id(&self) -> &str;
}

macro_rules! impl_rpc_req {
    ($ty:ty, $prefix:expr $(, $cid:ident)?) => {
        impl RpcRequest for $ty {
            fn prepare(&mut self, _boot_id: &str) {
                if self.request_id.is_empty() { self.request_id = make_request_id($prefix); }
                $(if self.$cid.is_empty() { self.$cid = _boot_id.to_owned(); })?
                self.header = now_header("map");
            }
            fn req_id(&self) -> &str { &self.request_id }
        }
    };
}

macro_rules! impl_rpc_reply {
    ($($ty:ty),* $(,)?) => {
        $(impl RpcReply for $ty { fn reply_id(&self) -> &str { &self.request_id } })*
    };
}

impl_rpc_req!(msg::NavigationCommandRequest, "nav", client_id);
impl_rpc_req!(msg::ExplorationCommandRequest, "exp");
impl_rpc_req!(msg::InspectionTaskRequest, "insp");
impl_rpc_req!(msg::OperatorMotionControl, "op");
impl_rpc_reply!(
    msg::NavigationCommandAck,
    msg::PlanResult,
    msg::SemanticViewResult,
    msg::RelocalizationResponse,
    msg::ExplorationCommandAck,
    msg::InspectionTaskAck,
    msg::OperatorMotionAck,
);

pub(super) struct RpcChannel<Req: lingtu_zenoh_bus::CdrEncode, Ack: RpcReply> {
    pub_: TypedPublisher<Req>,
    sub: TypedSubscriber<Ack>,
    demux: RpcDemux<Ack>,
    retry_ms: u64,
    slice_ms: u64,
    min_timeout_ms: c_int,
    label: &'static str,
}

impl<Req: lingtu_zenoh_bus::CdrEncode, Ack: RpcReply> RpcChannel<Req, Ack> {
    pub(super) fn open(
        session: &BusSession,
        req: topics::TopicContract,
        ack: topics::TopicContract,
        retry_ms: u64,
        slice_ms: u64,
        min_timeout_ms: c_int,
        label: &'static str,
    ) -> Result<Self, String> {
        Ok(Self {
            pub_: session.declare_typed_publisher(req.wire_key, req.qos)?,
            sub: session.declare_typed_subscriber(ack.wire_key, ack.qos)?,
            demux: RpcDemux::default(),
            retry_ms,
            slice_ms,
            min_timeout_ms,
            label,
        })
    }

    pub(super) fn call(&self, req: &Req, req_id: &str, timeout_ms: c_int) -> Result<Ack, String> {
        self.demux.exchange(
            req_id,
            Duration::from_millis(timeout_ms.max(self.min_timeout_ms) as u64),
            Duration::from_millis(self.retry_ms),
            Duration::from_millis(self.slice_ms),
            || self.pub_.publish(req),
            |w| self.sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || self.sub.take().map(|o| o.map(|(m, _)| m)),
            Ack::reply_id,
            format!("{} timed out (request_id={req_id})", self.label),
        )
    }

    pub(super) fn send(&self, mut req: Req, boot_id: &str, timeout_ms: c_int) -> Result<Ack, String>
    where
        Req: RpcRequest,
    {
        req.prepare(boot_id);
        self.call(&req, req.req_id(), timeout_ms)
    }
}

pub(super) fn fill_nav_receipt(dst: &mut CNavigationCommandReceipt, ack: &msg::NavigationCommandAck) {
    c_fill_fields!(dst, ack;
        str: [task_id, request_id, reason], copy: [kind], bool_i32: [accepted],
        endpoint_timestamp_s = stamp_to_s(&ack.header.stamp),
    );
}

pub(super) fn fill_explore_receipt(dst: &mut CExplorationCommandReceipt, ack: &msg::ExplorationCommandAck) {
    c_fill_fields!(dst, ack; str: [request_id, exploration_run_id, reason], bool_i32: [accepted, duplicate],);
}

pub(super) fn fill_op_receipt(dst: &mut COperatorMotionReceipt, ack: &msg::OperatorMotionAck) {
    c_fill_fields!(dst, ack;
        str: [request_id, source_id, reason],
        copy: [action, source_epoch, source_sequence, accepted_sequence, final_output_sequence],
        bool_i32: [accepted],
        endpoint_timestamp_s = stamp_to_s(&ack.header.stamp),
    );
}

pub(super) fn fill_goal_status(dst: &mut CNavigationGoalStatus, gs: &msg::NavigationGoalStatus) {
    c_fill_fields!(dst, gs;
        header, str: [boot_id, task_id, request_id, reason], copy: [state, goal_epoch],
        sequence = gs.event_sequence,
    );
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
        Ok(Err(e)) => { set_last_error(&e); -1 }
        Err(_) => { set_last_error("panic in native navigation client"); -1 }
    }
}

pub(super) unsafe fn with_out_ptr<T, F>(handle: *mut c_void, out: *mut T, name: &str, f: F) -> c_int
where
    F: FnOnce(&NavClientHandle, &mut T) -> Result<c_int, String>,
{
    with_handle(handle, |c| {
        let dst = out.as_mut().ok_or_else(|| format!("{name} pointer is null"))?;
        f(c, dst)
    })
}

/// Two-phase probe-then-copy helper: preserves a probed snapshot while caller reallocates.
pub(super) fn poll_pending_slot<M: lingtu_zenoh_bus::CdrDecode, C>(
    sub: &TypedSubscriber<M>,
    seq: &mut u64,
    slot: &mut Option<(u64, M)>,
    ctx: &mut C,
    probe: bool,
    accept: impl FnOnce(&mut C, &M, u64, bool, u64) -> bool,
    deliver: impl FnOnce(&mut C, u64, &M) -> bool,
) -> Result<c_int, String> {
    if slot.is_none() || probe {
        if let Some((sample, _, drained)) = sub.take_latest()? {
            let drained_u64 = drained as u64;
            let next_seq = *seq + drained_u64;
            if accept(ctx, &sample, drained_u64, slot.is_some(), next_seq) {
                *seq = next_seq;
                *slot = Some((next_seq, sample));
            }
        }
    }
    let Some((sample_seq, ref sample)) = *slot else { return Ok(0); };
    if deliver(ctx, sample_seq, sample) {
        *slot = None;
        Ok(1)
    } else {
        Ok(2)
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
    let l = cloud.xyz_layout(false, false)?;
    let count = (cloud.data.len() / l.step).min(MAP_SCENE_MAX_POINTS_PER_LAYER);
    if count == 0 {
        return None;
    }
    let packed_le_xyzi = cfg!(target_endian = "little")
        && !cloud.is_bigendian && l.step == 16 && l.ox == 0 && l.oy == 4 && l.oz == 8 && l.oi == Some(12);
    Some(CloudXyziLayout { ox: l.ox, oy: l.oy, oz: l.oz, oi: l.oi, step: l.step, count, packed_le_xyzi })
}

/// # Safety
/// Caller must ensure `dst` points to a writable buffer of at least `layout.count` elements.
pub(super) unsafe fn write_cloud_xyzi(cloud: &msg::PointCloud2, layout: &CloudXyziLayout, dst: *mut CMapScenePoint) {
    if layout.count == 0 || dst.is_null() {
        return;
    }
    if layout.packed_le_xyzi {
        ptr::copy_nonoverlapping(cloud.data.as_ptr(), dst.cast::<u8>(), layout.count * std::mem::size_of::<CMapScenePoint>());
        return;
    }
    let rf = |off: usize| -> f32 {
        cloud.data.get(off..off + 4).map_or(0.0, |b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    for (i, slot) in slice::from_raw_parts_mut(dst, layout.count).iter_mut().enumerate() {
        let base = i * layout.step;
        *slot = CMapScenePoint {
            x: rf(base + layout.ox), y: rf(base + layout.oy), z: rf(base + layout.oz),
            intensity: layout.oi.map_or(0.0, |o| rf(base + o)),
        };
    }
}

pub(super) fn grid_header_from_msg(g: &msg::MapGrid) -> CMapSceneGridHeader {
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
        cell_count: g.data.len().min(MAP_SCENE_MAX_GRID_CELLS_PER_LAYER) as u64,
    }
}
