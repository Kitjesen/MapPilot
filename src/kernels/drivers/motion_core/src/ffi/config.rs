use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{MotionError, LT_MOTION_ERR_NULL_PTR, LT_MOTION_OK};
use crate::config::{load_config, DriverConfig, USAGE_TEXT};

use super::{
    clear_last_error, ffi_guard, ffi_ptr_guard, set_last_error, LtMotionLimits, LtMotionStr,
};

pub type LtMotionEnvGetFn = Option<extern "C" fn(name: *const c_char, ctx: *mut c_void) -> *const c_char>;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionConfigView {
    pub robot: LtMotionStr,
    pub network_interface: LtMotionStr,
    pub host: LtMotionStr,
    pub tls_ca_file: LtMotionStr,
    pub tls_cert_file: LtMotionStr,
    pub tls_key_file: LtMotionStr,
    pub tls_server_name: LtMotionStr,
    pub stairs_up_profile: LtMotionStr,
    pub stairs_down_profile: LtMotionStr,
    pub status_file: LtMotionStr,
    pub domain_id: i32,
    pub port: u16,
    pub help: u8,
    pub _pad: u8,
    pub limits: LtMotionLimits,
    pub tilt_limit_deg: f64,
    pub poll_hz: f64,
    pub rpc_timeout_ms: i64,
    pub reconnect_delay_ms: i64,
}

pub struct LtMotionConfigHandle {
    config: DriverConfig,
}

static USAGE_CSTR: &[u8] = concat!(
    "usage: lingtu_driver [options]\n",
    "  --robot NAME          doso or go2\n",
    "  --network-interface IFACE  Go2 DDS discovery interface\n",
    "  --stairs-up-profile NAME    installed ascent controller profile\n",
    "  --stairs-down-profile NAME  installed descent controller profile\n",
    "  --domain-id N          CycloneDDS domain\n",
    "  --host HOST            Brainstem gRPC host\n",
    "  --port PORT            Brainstem gRPC port\n",
    "  remote hosts require LINGTU_BRAINSTEM_TLS_{CA,CERT,KEY}_FILE\n",
    "  --max-linear MPS       physical vx/vy limit in m/s\n",
    "  --max-angular RPS      physical yaw-rate limit in rad/s\n",
    "  --cmd-timeout-ms MS    zero command watchdog\n",
    "  --poll-hz HZ           DDS polling rate (minimum 10 Hz)\n",
    "  --rpc-timeout-ms MS    per-adapter command deadline\n",
    "  --reconnect-ms MS      zero-probe retry interval\n",
    "  --status-file PATH     atomic readiness JSON\n",
    "\0"
)
.as_bytes();

#[no_mangle]
pub extern "C" fn lt_motion_config_usage() -> *const c_char {
    debug_assert_eq!(&USAGE_CSTR[..USAGE_CSTR.len() - 1], USAGE_TEXT.as_bytes());
    USAGE_CSTR.as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_motion_config_load(
    env_get: LtMotionEnvGetFn,
    env_ctx: *mut c_void,
    argv: *const *const c_char,
    argc: usize,
) -> *mut LtMotionConfigHandle {
    ffi_ptr_guard(|| {
        let mut owned_args: Vec<String> = Vec::new();
        if argc > 1 {
            if argv.is_null() {
                return Err(MotionError {
                    code: LT_MOTION_ERR_NULL_PTR,
                    message: "null argv with argc > 1".to_string(),
                });
            }
            for i in 1..argc {
                let ptr = unsafe { *argv.add(i) };
                if ptr.is_null() {
                    return Err(MotionError::runtime("null argv element"));
                }
                let s = unsafe { CStr::from_ptr(ptr) }
                    .to_string_lossy()
                    .into_owned();
                owned_args.push(s);
            }
        }
        let arg_refs: Vec<&str> = owned_args.iter().map(String::as_str).collect();
        let config = load_config(
            |name| {
                if let Some(getter) = env_get {
                    let cname = CString::new(name).ok()?;
                    let raw = getter(cname.as_ptr(), env_ctx);
                    if raw.is_null() {
                        return None;
                    }
                    Some(unsafe { CStr::from_ptr(raw) }.to_string_lossy().into_owned())
                } else {
                    std::env::var(name).ok()
                }
            },
            &arg_refs,
        )?;
        Ok(Box::into_raw(Box::new(LtMotionConfigHandle { config })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_config_view(
    handle: *const LtMotionConfigHandle,
    out: *mut LtMotionConfigView,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in config_view");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let c = &(*handle).config;
            *out = LtMotionConfigView {
                robot: LtMotionStr::from_str(&c.robot),
                network_interface: LtMotionStr::from_str(&c.network_interface),
                host: LtMotionStr::from_str(&c.host),
                tls_ca_file: LtMotionStr::from_str(&c.brainstem_tls.ca_file),
                tls_cert_file: LtMotionStr::from_str(&c.brainstem_tls.certificate_file),
                tls_key_file: LtMotionStr::from_str(&c.brainstem_tls.private_key_file),
                tls_server_name: LtMotionStr::from_str(&c.brainstem_tls.server_name),
                stairs_up_profile: LtMotionStr::from_str(&c.stairs_up_profile),
                stairs_down_profile: LtMotionStr::from_str(&c.stairs_down_profile),
                status_file: LtMotionStr::from_str(&c.status_file),
                domain_id: c.domain_id,
                port: c.port,
                help: u8::from(c.help),
                _pad: 0,
                limits: c.limits.into(),
                tilt_limit_deg: c.tilt_limit_deg,
                poll_hz: c.poll_hz,
                rpc_timeout_ms: c.rpc_timeout_ms,
                reconnect_delay_ms: c.reconnect_delay_ms,
            };
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_config_destroy(handle: *mut LtMotionConfigHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
