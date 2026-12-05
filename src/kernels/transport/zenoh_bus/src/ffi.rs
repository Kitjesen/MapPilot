//! C ABI surface (`cdylib`) consumed by Python `src/transport/zenoh_client.py`.

use std::borrow::Cow;
use std::cell::RefCell;
use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;
use std::time::Duration;

use zenoh::shm::ZShmMut;

use crate::qos::QosProfile;
use crate::session::{
    BusLivelinessToken, BusPublisher, BusQuerier, BusQueryable, BusSession, BusSubscriber,
    ReceivedSample,
};

pub const LT_ZBUS_OK: i32 = 0;
pub const LT_ZBUS_ERR_INVALID_ARG: i32 = -1;
pub const LT_ZBUS_ERR_TRANSPORT: i32 = -2;
pub const LT_ZBUS_ERR_TIMEOUT: i32 = -3;
pub const LT_ZBUS_ERR_NO_DATA: i32 = -4;

#[repr(C)]
pub struct LtZbusPubStats {
    pub published: u64,
    pub shm_published: u64,
    pub heap_fallback: u64,
    pub shm_alloc_failed: u64,
}

#[repr(C)]
pub struct LtZbusSubStats {
    pub received: u64,
    pub dropped: u64,
    pub shm_received: u64,
    pub net_received: u64,
    pub last_latency_ns: u64,
}

pub struct BusSampleHandle {
    sample: ReceivedSample,
    owned: Option<Vec<u8>>,
    data_ptr: *const u8,
    data_len: usize,
}

impl BusSampleHandle {
    fn from_sample(sample: ReceivedSample) -> Box<Self> {
        let mut boxed = Box::new(Self {
            sample,
            owned: None,
            data_ptr: ptr::null(),
            data_len: 0,
        });
        let (ptr, len, owned) = match boxed.sample.as_bytes() {
            Cow::Borrowed(s) => (s.as_ptr(), s.len(), None),
            Cow::Owned(v) => (ptr::null(), v.len(), Some(v)),
        };
        boxed.owned = owned;
        if let Some(ref v) = boxed.owned {
            boxed.data_ptr = v.as_ptr();
            boxed.data_len = v.len();
        } else {
            boxed.data_ptr = ptr;
            boxed.data_len = len;
        }
        boxed
    }
}

pub struct BusShmBufHandle {
    buf: ZShmMut,
}

#[repr(C)]
pub struct LtZbusOwnedBytes {
    pub data: *mut u8,
    pub len: usize,
    pub cap: usize,
}

impl LtZbusOwnedBytes {
    pub fn empty() -> Self {
        Self {
            data: ptr::null_mut(),
            len: 0,
            cap: 0,
        }
    }

    pub fn from_vec(mut v: Vec<u8>) -> Self {
        if v.is_empty() {
            return Self::empty();
        }
        let out = Self {
            data: v.as_mut_ptr(),
            len: v.len(),
            cap: v.capacity(),
        };
        std::mem::forget(v);
        out
    }

    /// # Safety
    /// Must only be called on buffers allocated by `LtZbusOwnedBytes::from_vec`.
    pub unsafe fn into_vec(self) -> Vec<u8> {
        if self.data.is_null() || self.cap == 0 {
            Vec::new()
        } else {
            unsafe { Vec::from_raw_parts(self.data, self.len, self.cap) }
        }
    }
}

pub type LtZbusQueryHandler = Option<
    unsafe extern "C" fn(
        key_expr: *const c_char,
        key_len: usize,
        payload: *const u8,
        payload_len: usize,
        reply_out: *mut LtZbusOwnedBytes,
        user_data: *mut c_void,
    ) -> i32,
>;

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::new("").unwrap());
}

fn set_last_error(msg: impl Into<String>) {
    let clean = msg.into().replace('\0', " ");
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = CString::new(clean).unwrap_or_else(|_| CString::new("error").unwrap());
    });
}

fn clear_last_error() {
    set_last_error("");
}

unsafe fn cstr_to_str<'a>(ptr: *const c_char) -> Result<&'a str, String> {
    if ptr.is_null() {
        return Err("null C string pointer".into());
    }
    unsafe { CStr::from_ptr(ptr) }
        .to_str()
        .map_err(|e| format!("invalid utf-8 string: {e}"))
}

#[no_mangle]
pub extern "C" fn lt_zbus_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_bytes_alloc(data: *const u8, len: usize) -> LtZbusOwnedBytes {
    if len == 0 || data.is_null() {
        return LtZbusOwnedBytes::empty();
    }
    let slice = unsafe { slice::from_raw_parts(data, len) };
    LtZbusOwnedBytes::from_vec(slice.to_vec())
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_bytes_free(bytes: LtZbusOwnedBytes) {
    let _ = unsafe { bytes.into_vec() };
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_session_open(
    domain_id: i32,
    config_json: *const c_char,
) -> *mut BusSession {
    clear_last_error();
    let res = catch_unwind(AssertUnwindSafe(|| {
        let cfg = if config_json.is_null() {
            None
        } else {
            Some(unsafe { cstr_to_str(config_json) }?)
        };
        BusSession::open(domain_id, cfg)
    }));
    match res {
        Ok(Ok(session)) => Box::into_raw(Box::new(session)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_session_open");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_session_close(session: *mut BusSession) {
    if !session.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(session) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_session_domain_id(session: *const BusSession) -> i32 {
    if session.is_null() {
        return 0;
    }
    unsafe { &*session }.domain_id()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_session_shm_enabled(session: *const BusSession) -> u8 {
    if session.is_null() {
        return 0;
    }
    u8::from(unsafe { &*session }.shm_enabled())
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_create(
    session: *mut BusSession,
    key_expr: *const c_char,
    qos_profile: u32,
) -> *mut BusPublisher {
    clear_last_error();
    if session.is_null() {
        set_last_error("null session");
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.declare_publisher(key, QosProfile::from_u32(qos_profile))
    }));
    match res {
        Ok(Ok(pub_handle)) => Box::into_raw(Box::new(pub_handle)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_publisher_create");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_publish(
    publisher: *mut BusPublisher,
    payload: *const u8,
    payload_len: usize,
) -> i32 {
    unsafe { lt_zbus_publisher_publish_ts(publisher, payload, payload_len, 0) }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_publish_ts(
    publisher: *mut BusPublisher,
    payload: *const u8,
    payload_len: usize,
    source_ts_ns: u64,
) -> i32 {
    if publisher.is_null() || (payload_len > 0 && payload.is_null()) {
        set_last_error("invalid publisher or payload pointer");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let pub_ref = unsafe { &*publisher };
        let data = if payload_len == 0 {
            &[]
        } else {
            unsafe { slice::from_raw_parts(payload, payload_len) }
        };
        pub_ref.publish_bytes_with_timestamp(data, source_ts_ns)
    }));
    match res {
        Ok(Ok(())) => LT_ZBUS_OK,
        Ok(Err(e)) => {
            set_last_error(e);
            LT_ZBUS_ERR_TRANSPORT
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_publisher_publish");
            LT_ZBUS_ERR_TRANSPORT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_matched_subscribers(
    publisher: *const BusPublisher,
) -> u32 {
    if publisher.is_null() {
        return 0;
    }
    unsafe { &*publisher }.matched_subscribers()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_stats(
    publisher: *const BusPublisher,
    out_stats: *mut LtZbusPubStats,
) -> i32 {
    if publisher.is_null() || out_stats.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let stats = unsafe { &*publisher }.stats();
    unsafe {
        *out_stats = LtZbusPubStats {
            published: stats.published,
            shm_published: stats.shm_published,
            heap_fallback: stats.heap_fallback,
            shm_alloc_failed: stats.shm_alloc_failed,
        };
    }
    LT_ZBUS_OK
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_alloc_shm(
    publisher: *mut BusPublisher,
    len: usize,
) -> *mut BusShmBufHandle {
    if publisher.is_null() || len == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*publisher }.alloc_shm(len)
    }));
    match res {
        Ok(Some(buf)) => Box::into_raw(Box::new(BusShmBufHandle { buf })),
        _ => ptr::null_mut(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_shm_buf_data(buf: *mut BusShmBufHandle) -> *mut u8 {
    if buf.is_null() {
        return ptr::null_mut();
    }
    unsafe { &mut *buf }.buf.as_mut().as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_shm_buf_len(buf: *const BusShmBufHandle) -> usize {
    if buf.is_null() {
        return 0;
    }
    unsafe { &*buf }.buf.len()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_publish_shm(
    publisher: *mut BusPublisher,
    buf: *mut BusShmBufHandle,
    source_ts_ns: u64,
) -> i32 {
    if buf.is_null() {
        set_last_error("null SHM buffer handle");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let owned = unsafe { Box::from_raw(buf) };
    if publisher.is_null() {
        set_last_error("invalid publisher pointer");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        unsafe { &*publisher }.publish_shm(owned.buf, source_ts_ns)
    }));
    match res {
        Ok(Ok(())) => LT_ZBUS_OK,
        Ok(Err(e)) => {
            set_last_error(e);
            LT_ZBUS_ERR_TRANSPORT
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_publisher_publish_shm");
            LT_ZBUS_ERR_TRANSPORT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_shm_buf_free(buf: *mut BusShmBufHandle) {
    if !buf.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(buf) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_publisher_destroy(publisher: *mut BusPublisher) {
    if !publisher.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(publisher) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_create(
    session: *mut BusSession,
    key_expr: *const c_char,
    qos_profile: u32,
) -> *mut BusSubscriber {
    clear_last_error();
    if session.is_null() {
        set_last_error("null session");
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.declare_subscriber(key, QosProfile::from_u32(qos_profile))
    }));
    match res {
        Ok(Ok(sub_handle)) => Box::into_raw(Box::new(sub_handle)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_subscriber_create");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_take(
    subscriber: *mut BusSubscriber,
    out_payload: *mut LtZbusOwnedBytes,
    out_recv_ns: *mut u64,
) -> i32 {
    unsafe { lt_zbus_subscriber_take_meta(subscriber, out_payload, out_recv_ns, ptr::null_mut()) }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_take_meta(
    subscriber: *mut BusSubscriber,
    out_payload: *mut LtZbusOwnedBytes,
    out_recv_ns: *mut u64,
    out_source_ns: *mut u64,
) -> i32 {
    if subscriber.is_null() || out_payload.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let sub_ref = unsafe { &*subscriber };
    match sub_ref.take() {
        Some(sample) => {
            let recv_ns = sample.recv_ns;
            let source_ns = sample.source_ns;
            unsafe {
                *out_payload = LtZbusOwnedBytes::from_vec(sample.into_vec());
                if !out_recv_ns.is_null() {
                    *out_recv_ns = recv_ns;
                }
                if !out_source_ns.is_null() {
                    *out_source_ns = source_ns;
                }
            }
            LT_ZBUS_OK
        }
        None => {
            unsafe { *out_payload = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_NO_DATA
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_wait_take(
    subscriber: *mut BusSubscriber,
    timeout_ms: u64,
    out_payload: *mut LtZbusOwnedBytes,
    out_recv_ns: *mut u64,
) -> i32 {
    unsafe {
        lt_zbus_subscriber_wait_take_meta(
            subscriber,
            timeout_ms,
            out_payload,
            out_recv_ns,
            ptr::null_mut(),
        )
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_wait_take_meta(
    subscriber: *mut BusSubscriber,
    timeout_ms: u64,
    out_payload: *mut LtZbusOwnedBytes,
    out_recv_ns: *mut u64,
    out_source_ns: *mut u64,
) -> i32 {
    if subscriber.is_null() || out_payload.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let sub_ref = unsafe { &*subscriber };
    match sub_ref.wait_take(Duration::from_millis(timeout_ms)) {
        Some(sample) => {
            let recv_ns = sample.recv_ns;
            let source_ns = sample.source_ns;
            unsafe {
                *out_payload = LtZbusOwnedBytes::from_vec(sample.into_vec());
                if !out_recv_ns.is_null() {
                    *out_recv_ns = recv_ns;
                }
                if !out_source_ns.is_null() {
                    *out_source_ns = source_ns;
                }
            }
            LT_ZBUS_OK
        }
        None => {
            unsafe { *out_payload = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TIMEOUT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_take_sample(
    subscriber: *mut BusSubscriber,
    out_sample: *mut *mut BusSampleHandle,
) -> i32 {
    if subscriber.is_null() || out_sample.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let sub_ref = unsafe { &*subscriber };
    match sub_ref.take() {
        Some(sample) => {
            unsafe { *out_sample = Box::into_raw(BusSampleHandle::from_sample(sample)) };
            LT_ZBUS_OK
        }
        None => {
            unsafe { *out_sample = ptr::null_mut() };
            LT_ZBUS_ERR_NO_DATA
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_wait_take_sample(
    subscriber: *mut BusSubscriber,
    timeout_ms: u64,
    out_sample: *mut *mut BusSampleHandle,
) -> i32 {
    if subscriber.is_null() || out_sample.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let sub_ref = unsafe { &*subscriber };
    match sub_ref.wait_take(Duration::from_millis(timeout_ms)) {
        Some(sample) => {
            unsafe { *out_sample = Box::into_raw(BusSampleHandle::from_sample(sample)) };
            LT_ZBUS_OK
        }
        None => {
            unsafe { *out_sample = ptr::null_mut() };
            LT_ZBUS_ERR_TIMEOUT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_data(sample: *const BusSampleHandle) -> *const u8 {
    if sample.is_null() {
        return ptr::null();
    }
    unsafe { &*sample }.data_ptr
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_len(sample: *const BusSampleHandle) -> usize {
    if sample.is_null() {
        return 0;
    }
    unsafe { &*sample }.data_len
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_recv_ns(sample: *const BusSampleHandle) -> u64 {
    if sample.is_null() {
        return 0;
    }
    unsafe { &*sample }.sample.recv_ns
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_source_ns(sample: *const BusSampleHandle) -> u64 {
    if sample.is_null() {
        return 0;
    }
    unsafe { &*sample }.sample.source_ns
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_is_shm(sample: *const BusSampleHandle) -> u8 {
    if sample.is_null() {
        return 0;
    }
    u8::from(unsafe { &*sample }.sample.is_shm)
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_sample_free(sample: *mut BusSampleHandle) {
    if !sample.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(sample) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_stats(
    subscriber: *const BusSubscriber,
    out_stats: *mut LtZbusSubStats,
) -> i32 {
    if subscriber.is_null() || out_stats.is_null() {
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let stats = unsafe { &*subscriber }.stats();
    unsafe {
        *out_stats = LtZbusSubStats {
            received: stats.received,
            dropped: stats.dropped,
            shm_received: stats.shm_received,
            net_received: stats.net_received,
            last_latency_ns: stats.last_latency_ns,
        };
    }
    LT_ZBUS_OK
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_pending(subscriber: *const BusSubscriber) -> usize {
    if subscriber.is_null() {
        return 0;
    }
    unsafe { &*subscriber }.pending()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_matched_publishers(
    subscriber: *const BusSubscriber,
) -> u32 {
    if subscriber.is_null() {
        return 0;
    }
    unsafe { &*subscriber }.matched_publishers()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_subscriber_destroy(subscriber: *mut BusSubscriber) {
    if !subscriber.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(subscriber) });
        }));
    }
}

struct SendUserData(*mut c_void);
unsafe impl Send for SendUserData {}
unsafe impl Sync for SendUserData {}
impl SendUserData {
    #[inline]
    fn as_ptr(&self) -> *mut c_void {
        self.0
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_queryable_create(
    session: *mut BusSession,
    key_expr: *const c_char,
    handler: LtZbusQueryHandler,
    user_data: *mut c_void,
) -> *mut BusQueryable {
    clear_last_error();
    let Some(cb) = handler else {
        set_last_error("null queryable handler");
        return ptr::null_mut();
    };
    if session.is_null() {
        set_last_error("null session");
        return ptr::null_mut();
    }
    let ud = SendUserData(user_data);
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.declare_queryable(key, move |req_key, req_payload| {
            let mut reply_buf = LtZbusOwnedBytes::empty();
            let rc = unsafe {
                cb(
                    req_key.as_ptr() as *const c_char,
                    req_key.len(),
                    req_payload.as_ptr(),
                    req_payload.len(),
                    &mut reply_buf,
                    ud.as_ptr(),
                )
            };
            if rc == LT_ZBUS_OK {
                Ok(unsafe { reply_buf.into_vec() })
            } else {
                unsafe {
                    let _ = reply_buf.into_vec();
                }
                Err(format!("queryable handler failed with code {rc}"))
            }
        })
    }));
    match res {
        Ok(Ok(q)) => Box::into_raw(Box::new(q)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_queryable_create");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_queryable_destroy(queryable: *mut BusQueryable) {
    if !queryable.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(queryable) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_get(
    session: *mut BusSession,
    key_expr: *const c_char,
    payload: *const u8,
    payload_len: usize,
    timeout_ms: u64,
    out_reply: *mut LtZbusOwnedBytes,
) -> i32 {
    clear_last_error();
    if session.is_null() || out_reply.is_null() || (payload_len > 0 && payload.is_null()) {
        set_last_error("invalid argument to lt_zbus_get");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        let req = if payload_len == 0 {
            &[]
        } else {
            unsafe { slice::from_raw_parts(payload, payload_len) }
        };
        sess.get(key, req, timeout_ms)
    }));
    match res {
        Ok(Ok(Some(bytes))) => {
            unsafe { *out_reply = LtZbusOwnedBytes::from_vec(bytes) };
            LT_ZBUS_OK
        }
        Ok(Ok(None)) => {
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TIMEOUT
        }
        Ok(Err(e)) => {
            set_last_error(e);
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_get");
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_querier_create(
    session: *mut BusSession,
    key_expr: *const c_char,
    timeout_ms: u64,
) -> *mut BusQuerier {
    clear_last_error();
    if session.is_null() {
        set_last_error("null session");
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.declare_querier(key, timeout_ms)
    }));
    match res {
        Ok(Ok(q)) => Box::into_raw(Box::new(q)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_querier_create");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_querier_get(
    querier: *mut BusQuerier,
    payload: *const u8,
    payload_len: usize,
    out_reply: *mut LtZbusOwnedBytes,
) -> i32 {
    clear_last_error();
    if querier.is_null() || out_reply.is_null() || (payload_len > 0 && payload.is_null()) {
        set_last_error("invalid argument to lt_zbus_querier_get");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let q = unsafe { &*querier };
        let req = if payload_len == 0 {
            &[]
        } else {
            unsafe { slice::from_raw_parts(payload, payload_len) }
        };
        q.get(req)
    }));
    match res {
        Ok(Ok(Some(bytes))) => {
            unsafe { *out_reply = LtZbusOwnedBytes::from_vec(bytes) };
            LT_ZBUS_OK
        }
        Ok(Ok(None)) => {
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TIMEOUT
        }
        Ok(Err(e)) => {
            set_last_error(e);
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_querier_get");
            unsafe { *out_reply = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_querier_matching(querier: *const BusQuerier) -> u8 {
    if querier.is_null() {
        return 0;
    }
    u8::from(unsafe { &*querier }.has_matching_queryables())
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_querier_destroy(querier: *mut BusQuerier) {
    if !querier.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(querier) });
        }));
    }
}

fn encode_json_string_array(items: &[String]) -> Vec<u8> {
    let mut out = String::from("[");
    for (idx, item) in items.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        out.push('"');
        for ch in item.chars() {
            match ch {
                '\\' => out.push_str("\\\\"),
                '"' => out.push_str("\\\""),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c => out.push(c),
            }
        }
        out.push('"');
    }
    out.push(']');
    out.into_bytes()
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_liveliness_declare(
    session: *mut BusSession,
    key_expr: *const c_char,
) -> *mut BusLivelinessToken {
    clear_last_error();
    if session.is_null() {
        set_last_error("null session");
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.declare_liveliness(key)
    }));
    match res {
        Ok(Ok(token)) => Box::into_raw(Box::new(token)),
        Ok(Err(e)) => {
            set_last_error(e);
            ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_liveliness_declare");
            ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_liveliness_destroy(token: *mut BusLivelinessToken) {
    if !token.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(token) });
        }));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_zbus_liveliness_get(
    session: *mut BusSession,
    key_expr: *const c_char,
    timeout_ms: u64,
    out_json: *mut LtZbusOwnedBytes,
) -> i32 {
    clear_last_error();
    if session.is_null() || out_json.is_null() {
        set_last_error("invalid argument to lt_zbus_liveliness_get");
        return LT_ZBUS_ERR_INVALID_ARG;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let key = unsafe { cstr_to_str(key_expr) }?;
        let sess = unsafe { &*session };
        sess.liveliness_keys(key, timeout_ms)
    }));
    match res {
        Ok(Ok(keys)) => {
            let bytes = encode_json_string_array(&keys);
            unsafe { *out_json = LtZbusOwnedBytes::from_vec(bytes) };
            LT_ZBUS_OK
        }
        Ok(Err(e)) => {
            set_last_error(e);
            unsafe { *out_json = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
        Err(_) => {
            set_last_error("panic in lt_zbus_liveliness_get");
            unsafe { *out_json = LtZbusOwnedBytes::empty() };
            LT_ZBUS_ERR_TRANSPORT
        }
    }
}
