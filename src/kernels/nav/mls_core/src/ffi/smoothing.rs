use crate::ffi::{lt_mls_free_pose_buffer, put_raw, LtMlsPoseBuffer};
use crate::route_check::{LtMlsCancelCheck, LtMlsPose};
use crate::smoothing::{check_route, smooth_route, LtMlsEdgeCheckFn, LtMlsSmoothCallbacks};

#[no_mangle]
pub extern "C" fn lt_mls_smooth_callbacks_size() -> u64 {
    std::mem::size_of::<LtMlsSmoothCallbacks>() as u64
}

#[no_mangle]
/// # Safety
///
/// `route` (when `route_len > 0`), `valid`, `context`, and `out_route` must
/// remain valid for the duration of the call. Returns `1` when valid, `0` when
/// invalid/cancelled, or negative on ABI error.
pub unsafe extern "C" fn lt_mls_check_route(
    route: *const LtMlsPose,
    route_len: u64,
    valid: Option<LtMlsEdgeCheckFn>,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    out_route: *mut LtMlsPoseBuffer,
) -> i32 {
    if (route_len > 0 && route.is_null()) || valid.is_none() || out_route.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let len = usize::try_from(route_len).map_err(|_| -3)?;
        let input = if len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(route, len)
        };
        let valid_fn = valid.unwrap();
        let out = &mut *out_route;
        lt_mls_free_pose_buffer(out);
        if input.is_empty() || cancel.is_some_and(|f| f(context) != 0) {
            return Ok(0);
        }
        let mut working = input.to_vec();
        let ok = check_route(
            &mut working,
            |a, b| valid_fn(a, b, context) != 0,
            || cancel.is_some_and(|f| f(context) != 0),
        );
        put_raw(working, &mut out.ptr, &mut out.len, &mut out.cap).map_err(|_| -3)?;
        Ok(i32::from(ok))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `route` (when `route_len > 0`), `callbacks` (and its callback context), and
/// `out_route` must remain valid for the duration of the call. Returns `0` on
/// success (empty `out_route` if invalid or cancelled), or negative on ABI error.
pub unsafe extern "C" fn lt_mls_smooth_route(
    route: *const LtMlsPose,
    route_len: u64,
    callbacks: *const LtMlsSmoothCallbacks,
    out_route: *mut LtMlsPoseBuffer,
) -> i32 {
    if (route_len > 0 && route.is_null()) || callbacks.is_null() || out_route.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let cb = *callbacks;
        let Some(valid_fn) = cb.valid else {
            return Err(-1);
        };
        let len = usize::try_from(route_len).map_err(|_| -3)?;
        let input = if len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(route, len)
        };
        let out = &mut *out_route;
        lt_mls_free_pose_buffer(out);
        let ctx = cb.context;
        let height_cb = cb.height.map(|hfn| {
            move |p: LtMlsPose| -> Option<f64> {
                let mut z = 0.0_f64;
                let rc = hfn(p, &mut z, ctx);
                (rc > 0 && z.is_finite()).then_some(z)
            }
        });
        let cost_cb = cb.cost.map(|cfn| move |a: LtMlsPose, b: LtMlsPose| cfn(a, b, ctx));
        let smoothed = smooth_route(
            input,
            |a, b| valid_fn(a, b, ctx) != 0,
            height_cb,
            || cb.cancel.is_some_and(|f| f(ctx) != 0),
            cost_cb,
        );
        put_raw(smoothed, &mut out.ptr, &mut out.len, &mut out.cap).map_err(|_| -3)?;
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}
