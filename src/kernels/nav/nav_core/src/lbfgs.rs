#![forbid(unsafe_code)]
//! Zero-dependency L-BFGS optimizer with More-Thuente (upstream SCAN default)
//! and Lewis-Overton weak-Wolfe line search.
//!
//! Matches `src/nav/cpp/planning/local/scan/upstream/bspline_opt/lbfgs.hpp`
//! return codes, parameter validation, cubic/quadratic interpolation, and
//! two-loop recursion numerically while reusing a contiguous workspace across
//! solves with zero per-iteration heap allocations.

pub const LBFGS_CONVERGENCE: i32 = 0;
pub const LBFGS_STOP: i32 = 1;
pub const LBFGS_ALREADY_MINIMIZED: i32 = 2;

pub const LBFGSERR_UNKNOWNERROR: i32 = -1024;
pub const LBFGSERR_LOGICERROR: i32 = -1023;
pub const LBFGSERR_CANCELED: i32 = -1022;
pub const LBFGSERR_INVALID_N: i32 = -1021;
pub const LBFGSERR_INVALID_MEMSIZE: i32 = -1020;
pub const LBFGSERR_INVALID_GEPSILON: i32 = -1019;
pub const LBFGSERR_INVALID_TESTPERIOD: i32 = -1018;
pub const LBFGSERR_INVALID_DELTA: i32 = -1017;
pub const LBFGSERR_INVALID_MINSTEP: i32 = -1016;
pub const LBFGSERR_INVALID_MAXSTEP: i32 = -1015;
pub const LBFGSERR_INVALID_FDECCOEFF: i32 = -1014;
pub const LBFGSERR_INVALID_SCURVCOEFF: i32 = -1013;
pub const LBFGSERR_INVALID_XTOL: i32 = -1012;
pub const LBFGSERR_INVALID_MAXLINESEARCH: i32 = -1011;
pub const LBFGSERR_OUTOFINTERVAL: i32 = -1010;
pub const LBFGSERR_INCORRECT_TMINMAX: i32 = -1009;
pub const LBFGSERR_ROUNDING_ERROR: i32 = -1008;
pub const LBFGSERR_MINIMUMSTEP: i32 = -1007;
pub const LBFGSERR_MAXIMUMSTEP: i32 = -1006;
pub const LBFGSERR_MAXIMUMLINESEARCH: i32 = -1005;
pub const LBFGSERR_MAXIMUMITERATION: i32 = -1004;
pub const LBFGSERR_WIDTHTOOSMALL: i32 = -1003;
pub const LBFGSERR_INVALIDPARAMETERS: i32 = -1002;
pub const LBFGSERR_INCREASEGRADIENT: i32 = -1001;

pub const LBFGS_LINESEARCH_MORETHUENTE: i32 = 0;
pub const LBFGS_LINESEARCH_LEWIS_OVERTON: i32 = 1;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanLbfgsParams {
    pub mem_size: i32,
    pub g_epsilon: f64,
    pub past: i32,
    pub delta: f64,
    pub max_iterations: i32,
    pub max_linesearch: i32,
    pub min_step: f64,
    pub max_step: f64,
    pub f_dec_coeff: f64,
    pub s_curv_coeff: f64,
    pub xtol: f64,
    /// `0` = More-Thuente (upstream default), `1` = Lewis-Overton weak Wolfe.
    pub line_search_mode: i32,
}

impl Default for LtScanLbfgsParams {
    fn default() -> Self {
        Self {
            mem_size: 8,
            g_epsilon: 1e-5,
            past: 0,
            delta: 1e-5,
            max_iterations: 0,
            max_linesearch: 40,
            min_step: 1e-20,
            max_step: 1e20,
            f_dec_coeff: 1e-4,
            s_curv_coeff: 0.9,
            xtol: 1.0e-16,
            line_search_mode: LBFGS_LINESEARCH_MORETHUENTE,
        }
    }
}

#[derive(Default, Clone)]
pub struct LbfgsWorkspace {
    xp: Vec<f64>,
    g: Vec<f64>,
    gp: Vec<f64>,
    d: Vec<f64>,
    lm_s: Vec<f64>,
    lm_y: Vec<f64>,
    lm_alpha: Vec<f64>,
    lm_ys: Vec<f64>,
    pf: Vec<f64>,
}

impl LbfgsWorkspace {
    pub fn new() -> Self {
        Self::default()
    }

    fn prepare(&mut self, n: usize, m: usize, past: usize) {
        let ensure = |buf: &mut Vec<f64>, len: usize| {
            if buf.len() < len {
                buf.resize(len, 0.0);
            }
            buf[..len].fill(0.0);
        };
        ensure(&mut self.xp, n);
        ensure(&mut self.g, n);
        ensure(&mut self.gp, n);
        ensure(&mut self.d, n);
        ensure(&mut self.lm_s, m * n);
        ensure(&mut self.lm_y, m * n);
        ensure(&mut self.lm_alpha, m);
        ensure(&mut self.lm_ys, m);
        ensure(&mut self.pf, past);
    }
}

pub fn strerror_cstr(err: i32) -> &'static [u8] {
    match err {
        LBFGS_CONVERGENCE => b"Success: reached convergence (g_epsilon).\0",
        LBFGS_STOP => b"Success: met stopping criteria (past f decrease less than delta).\0",
        LBFGS_ALREADY_MINIMIZED => {
            b"The initial variables already minimize the objective function.\0"
        }
        LBFGSERR_UNKNOWNERROR => b"Unknown error.\0",
        LBFGSERR_LOGICERROR => b"Logic error.\0",
        LBFGSERR_CANCELED => b"The minimization process has been canceled.\0",
        LBFGSERR_INVALID_N => b"Invalid number of variables specified.\0",
        LBFGSERR_INVALID_MEMSIZE => b"Invalid parameter lbfgs_parameter_t::mem_size specified.\0",
        LBFGSERR_INVALID_GEPSILON => {
            b"Invalid parameter lbfgs_parameter_t::g_epsilon specified.\0"
        }
        LBFGSERR_INVALID_TESTPERIOD => b"Invalid parameter lbfgs_parameter_t::past specified.\0",
        LBFGSERR_INVALID_DELTA => b"Invalid parameter lbfgs_parameter_t::delta specified.\0",
        LBFGSERR_INVALID_MINSTEP => b"Invalid parameter lbfgs_parameter_t::min_step specified.\0",
        LBFGSERR_INVALID_MAXSTEP => b"Invalid parameter lbfgs_parameter_t::max_step specified.\0",
        LBFGSERR_INVALID_FDECCOEFF => {
            b"Invalid parameter lbfgs_parameter_t::f_dec_coeff specified.\0"
        }
        LBFGSERR_INVALID_SCURVCOEFF => {
            b"Invalid parameter lbfgs_parameter_t::s_curv_coeff specified.\0"
        }
        LBFGSERR_INVALID_XTOL => b"Invalid parameter lbfgs_parameter_t::xtol specified.\0",
        LBFGSERR_INVALID_MAXLINESEARCH => {
            b"Invalid parameter lbfgs_parameter_t::max_linesearch specified.\0"
        }
        LBFGSERR_OUTOFINTERVAL => b"The line-search step went out of the interval of uncertainty.\0",
        LBFGSERR_INCORRECT_TMINMAX => {
            b"A logic error occurred; alternatively, the interval of uncertainty became too small.\0"
        }
        LBFGSERR_ROUNDING_ERROR => {
            b"A rounding error occurred; alternatively, no line-search step satisfies the sufficient decrease and curvature conditions.\0"
        }
        LBFGSERR_MINIMUMSTEP => {
            b"The line-search step became smaller than lbfgs_parameter_t::min_step.\0"
        }
        LBFGSERR_MAXIMUMSTEP => {
            b"The line-search step became larger than lbfgs_parameter_t::max_step.\0"
        }
        LBFGSERR_MAXIMUMLINESEARCH => {
            b"The line-search routine reaches the maximum number of evaluations.\0"
        }
        LBFGSERR_MAXIMUMITERATION => {
            b"The algorithm routine reaches the maximum number of iterations.\0"
        }
        LBFGSERR_WIDTHTOOSMALL => {
            b"Relative width of the interval of uncertainty is at most lbfgs_parameter_t::xtol.\0"
        }
        LBFGSERR_INVALIDPARAMETERS => b"A logic error (negative line-search step) occurred.\0",
        LBFGSERR_INCREASEGRADIENT => {
            b"The current search direction increases the objective function value.\0"
        }
        _ => b"(unknown)\0",
    }
}

#[inline(always)]
fn vecdot(x: &[f64], y: &[f64]) -> f64 {
    let mut s = 0.0;
    for (&a, &b) in x.iter().zip(y.iter()) {
        s += a * b;
    }
    s
}

#[inline(always)]
fn vec2norm(x: &[f64]) -> f64 {
    vecdot(x, x).sqrt()
}

#[inline(always)]
fn vecadd(y: &mut [f64], x: &[f64], c: f64) {
    for (yi, &xi) in y.iter_mut().zip(x.iter()) {
        *yi += c * xi;
    }
}

#[inline(always)]
fn vecncpy(y: &mut [f64], x: &[f64]) {
    for (yi, &xi) in y.iter_mut().zip(x.iter()) {
        *yi = -xi;
    }
}

#[inline(always)]
fn vecdiff(z: &mut [f64], x: &[f64], y: &[f64]) {
    for ((zi, &xi), &yi) in z.iter_mut().zip(x.iter()).zip(y.iter()) {
        *zi = xi - yi;
    }
}

#[inline(always)]
fn vecscale(y: &mut [f64], c: f64) {
    for yi in y.iter_mut() {
        *yi *= c;
    }
}

#[inline]
fn cubic_minimizer(u: f64, fu: f64, du: f64, v: f64, fv: f64, dv: f64) -> f64 {
    let d = v - u;
    let theta = (fu - fv) * 3.0 / d + du + dv;
    let p = theta.abs();
    let q = du.abs();
    let r = dv.abs();
    let mut s = if p >= q { p } else { q };
    if r > s {
        s = r;
    }
    let a = theta / s;
    let mut gamm = s * (a * a - (du / s) * (dv / s)).sqrt();
    if v < u {
        gamm = -gamm;
    }
    let p2 = gamm - du + theta;
    let q2 = gamm - du + gamm + dv;
    let r2 = p2 / q2;
    u + r2 * d
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn cubic_minimizer2(
    u: f64,
    fu: f64,
    du: f64,
    v: f64,
    fv: f64,
    dv: f64,
    xmin: f64,
    xmax: f64,
) -> f64 {
    let d = v - u;
    let theta = (fu - fv) * 3.0 / d + du + dv;
    let p = theta.abs();
    let q = du.abs();
    let r = dv.abs();
    let mut s = if p >= q { p } else { q };
    if r > s {
        s = r;
    }
    let a = theta / s;
    let mut gamm = a * a - (du / s) * (dv / s);
    gamm = if gamm > 0.0 { s * gamm.sqrt() } else { 0.0 };
    if u < v {
        gamm = -gamm;
    }
    let p2 = gamm - dv + theta;
    let q2 = gamm - dv + gamm + du;
    let r2 = p2 / q2;
    if r2 < 0.0 && gamm != 0.0 {
        v - r2 * d
    } else if d > 0.0 {
        xmax
    } else {
        xmin
    }
}

#[inline]
fn quad_minimizer(u: f64, fu: f64, du: f64, v: f64, fv: f64) -> f64 {
    let a = v - u;
    u + du / ((fu - fv) / a + du) / 2.0 * a
}

#[inline]
fn quad_minimizer2(u: f64, du: f64, v: f64, dv: f64) -> f64 {
    let a = u - v;
    v + dv / (dv - du) * a
}

/// Safeguarded More-Thuente trial step & interval-of-uncertainty update.
#[allow(clippy::too_many_arguments)]
pub fn update_trial_interval(
    x: &mut f64,
    fx: &mut f64,
    dx: &mut f64,
    y: &mut f64,
    fy: &mut f64,
    dy: &mut f64,
    t: &mut f64,
    ft: &mut f64,
    dt: &mut f64,
    tmin: f64,
    tmax: f64,
    brackt: &mut i32,
) -> i32 {
    let dsign = (*dt) * ((*dx) / (*dx).abs()) < 0.0;

    if *brackt != 0 {
        let lo = if *x <= *y { *x } else { *y };
        let hi = if *x >= *y { *x } else { *y };
        if *t <= lo || hi <= *t {
            return LBFGSERR_OUTOFINTERVAL;
        }
        if 0.0 <= (*dx) * (*t - *x) {
            return LBFGSERR_INCREASEGRADIENT;
        }
        if tmax < tmin {
            return LBFGSERR_INCORRECT_TMINMAX;
        }
    }

    let bound: bool;
    let mut newt: f64;

    if *fx < *ft {
        // Case 1: higher function value.
        *brackt = 1;
        bound = true;
        let mc = cubic_minimizer(*x, *fx, *dx, *t, *ft, *dt);
        let mq = quad_minimizer(*x, *fx, *dx, *t, *ft);
        newt = if (mc - *x).abs() < (mq - *x).abs() {
            mc
        } else {
            mc + 0.5 * (mq - mc)
        };
    } else if dsign {
        // Case 2: lower function value and derivatives of opposite sign.
        *brackt = 1;
        bound = false;
        let mc = cubic_minimizer(*x, *fx, *dx, *t, *ft, *dt);
        let mq = quad_minimizer2(*x, *dx, *t, *dt);
        newt = if (mc - *t).abs() > (mq - *t).abs() {
            mc
        } else {
            mq
        };
    } else if (*dt).abs() < (*dx).abs() {
        // Case 3: lower function value, same-sign derivatives, decreasing slope magnitude.
        bound = true;
        let mc = cubic_minimizer2(*x, *fx, *dx, *t, *ft, *dt, tmin, tmax);
        let mq = quad_minimizer2(*x, *dx, *t, *dt);
        if *brackt != 0 {
            newt = if (*t - mc).abs() < (*t - mq).abs() {
                mc
            } else {
                mq
            };
        } else {
            newt = if (*t - mc).abs() > (*t - mq).abs() {
                mc
            } else {
                mq
            };
        }
    } else {
        // Case 4: lower function value, same-sign derivatives, non-decreasing slope magnitude.
        bound = false;
        if *brackt != 0 {
            newt = cubic_minimizer(*t, *ft, *dt, *y, *fy, *dy);
        } else if *x < *t {
            newt = tmax;
        } else {
            newt = tmin;
        }
    }

    // Update interval of uncertainty.
    if *fx < *ft {
        *y = *t;
        *fy = *ft;
        *dy = *dt;
    } else {
        if dsign {
            *y = *x;
            *fy = *fx;
            *dy = *dx;
        }
        *x = *t;
        *fx = *ft;
        *dx = *dt;
    }

    // Clip to [tmin, tmax].
    if tmax < newt {
        newt = tmax;
    }
    if newt < tmin {
        newt = tmin;
    }

    // Safeguard when close to upper bound of the bracket.
    if *brackt != 0 && bound {
        let mq = *x + 0.66 * (*y - *x);
        if *x < *y {
            if mq < newt {
                newt = mq;
            }
        } else if newt < mq {
            newt = mq;
        }
    }

    *t = newt;
    0
}

#[allow(clippy::too_many_arguments)]
fn line_search_morethuente<F, P>(
    x: &mut [f64],
    f: &mut f64,
    g: &mut [f64],
    s: &[f64],
    stp: &mut f64,
    xp: &[f64],
    stpmin: f64,
    stpmax: f64,
    param: &LtScanLbfgsParams,
    eval: &mut F,
    progress: &mut Option<&mut P>,
) -> i32
where
    F: FnMut(&[f64], &mut [f64]) -> f64,
    P: FnMut(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
{
    let n = x.len();
    if *stp <= 0.0 {
        return LBFGSERR_INVALIDPARAMETERS;
    }

    let dginit = vecdot(g, s);
    if 0.0 < dginit {
        return LBFGSERR_INCREASEGRADIENT;
    }

    let mut count = 0i32;
    let mut brackt = 0i32;
    let mut stage1 = true;
    let mut uinfo = 0i32;

    let finit = *f;
    let dgtest = param.f_dec_coeff * dginit;
    let mut width = stpmax - stpmin;
    let mut prev_width = 2.0 * width;

    let mut stx = 0.0_f64;
    let mut fx = finit;
    let mut dgx = dginit;
    let mut sty = 0.0_f64;
    let mut fy = finit;
    let mut dgy = dginit;

    loop {
        // Match upstream lbfgs.hpp timing: progress / early-exit checked at top of line search.
        if let Some(ref mut proc_progress) = progress {
            let xnorm = vec2norm(x);
            let gnorm = vec2norm(g);
            if proc_progress(x, g, fx, xnorm, gnorm, *stp, n as i32, 0, 0) != 0 {
                return LBFGSERR_CANCELED;
            }
        }

        let (stmin, stmax) = if brackt != 0 {
            (if stx <= sty { stx } else { sty }, if stx >= sty { stx } else { sty })
        } else {
            (stx, *stp + 4.0 * (*stp - stx))
        };

        if *stp < stpmin {
            *stp = stpmin;
        }
        if stpmax < *stp {
            *stp = stpmax;
        }

        if (brackt != 0
            && ((*stp <= stmin || stmax <= *stp)
                || param.max_linesearch <= count + 1
                || uinfo != 0))
            || (brackt != 0 && (stmax - stmin <= param.xtol * stmax))
        {
            *stp = stx;
        }

        x.copy_from_slice(xp);
        vecadd(x, s, *stp);

        *f = eval(x, g);
        let mut dg = vecdot(g, s);
        let ftest1 = finit + (*stp) * dgtest;
        count += 1;

        if brackt != 0 && ((*stp <= stmin || stmax <= *stp) || uinfo != 0) {
            return LBFGSERR_ROUNDING_ERROR;
        }
        if *stp == stpmax && *f <= ftest1 && dg <= dgtest {
            return LBFGSERR_MAXIMUMSTEP;
        }
        if *stp == stpmin && (ftest1 < *f || dgtest <= dg) {
            return LBFGSERR_MINIMUMSTEP;
        }
        if brackt != 0 && (stmax - stmin) <= param.xtol * stmax {
            return LBFGSERR_WIDTHTOOSMALL;
        }
        if param.max_linesearch <= count {
            return LBFGSERR_MAXIMUMLINESEARCH;
        }
        if *f <= ftest1 && dg.abs() <= param.s_curv_coeff * (-dginit) {
            return count;
        }

        let min_coeff = if param.f_dec_coeff <= param.s_curv_coeff {
            param.f_dec_coeff
        } else {
            param.s_curv_coeff
        };
        if stage1 && *f <= ftest1 && min_coeff * dginit <= dg {
            stage1 = false;
        }

        if stage1 && ftest1 < *f && *f <= fx {
            let mut fm = *f - (*stp) * dgtest;
            let mut fxm = fx - stx * dgtest;
            let mut fym = fy - sty * dgtest;
            let mut dgm = dg - dgtest;
            let mut dgxm = dgx - dgtest;
            let mut dgym = dgy - dgtest;

            uinfo = update_trial_interval(
                &mut stx,
                &mut fxm,
                &mut dgxm,
                &mut sty,
                &mut fym,
                &mut dgym,
                stp,
                &mut fm,
                &mut dgm,
                stmin,
                stmax,
                &mut brackt,
            );

            fx = fxm + stx * dgtest;
            fy = fym + sty * dgtest;
            dgx = dgxm + dgtest;
            dgy = dgym + dgtest;
        } else {
            uinfo = update_trial_interval(
                &mut stx,
                &mut fx,
                &mut dgx,
                &mut sty,
                &mut fy,
                &mut dgy,
                stp,
                f,
                &mut dg,
                stmin,
                stmax,
                &mut brackt,
            );
        }

        if brackt != 0 {
            if 0.66 * prev_width <= (sty - stx).abs() {
                *stp = stx + 0.5 * (sty - stx);
            }
            prev_width = width;
            width = (sty - stx).abs();
        }
    }
}

/// Weak-Wolfe Lewis-Overton bracketing line search (for nonsmooth objectives
/// when `param.line_search_mode == LBFGS_LINESEARCH_LEWIS_OVERTON`).
#[allow(clippy::too_many_arguments)]
fn line_search_lewis_overton<F, P>(
    x: &mut [f64],
    f: &mut f64,
    g: &mut [f64],
    s: &[f64],
    stp: &mut f64,
    xp: &[f64],
    stpmin: f64,
    stpmax: f64,
    param: &LtScanLbfgsParams,
    eval: &mut F,
    progress: &mut Option<&mut P>,
) -> i32
where
    F: FnMut(&[f64], &mut [f64]) -> f64,
    P: FnMut(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
{
    let n = x.len();
    if *stp <= 0.0 {
        return LBFGSERR_INVALIDPARAMETERS;
    }

    let dginit = vecdot(g, s);
    if 0.0 < dginit {
        return LBFGSERR_INCREASEGRADIENT;
    }

    let finit = *f;
    let dgtest = param.f_dec_coeff * dginit;
    let curv_test = param.s_curv_coeff * dginit;

    let mut count = 0i32;
    let mut brackt = false;
    let mut touched_max = false;
    let mut lo = 0.0_f64;
    let mut hi = stpmax;

    loop {
        if let Some(ref mut proc_progress) = progress {
            let xnorm = vec2norm(x);
            let gnorm = vec2norm(g);
            if proc_progress(x, g, *f, xnorm, gnorm, *stp, n as i32, 0, 0) != 0 {
                return LBFGSERR_CANCELED;
            }
        }

        if *stp < stpmin {
            *stp = stpmin;
        }
        if *stp > stpmax {
            *stp = stpmax;
        }

        x.copy_from_slice(xp);
        vecadd(x, s, *stp);

        *f = eval(x, g);
        let dg = vecdot(g, s);
        count += 1;

        if *f - finit > (*stp) * dgtest {
            hi = *stp;
            brackt = true;
        } else if dg < curv_test {
            lo = *stp;
        } else {
            return count;
        }

        if count >= param.max_linesearch {
            return LBFGSERR_MAXIMUMLINESEARCH;
        }
        if brackt && (hi - lo) <= param.xtol * hi.max(1.0) {
            return LBFGSERR_WIDTHTOOSMALL;
        }

        if brackt {
            *stp = 0.5 * (lo + hi);
        } else {
            if *stp >= stpmax {
                if touched_max {
                    return LBFGSERR_MAXIMUMSTEP;
                }
                touched_max = true;
            }
            *stp = (*stp * 2.0).min(stpmax);
        }

        if *stp <= stpmin {
            return LBFGSERR_MINIMUMSTEP;
        }
    }
}

/// Run L-BFGS minimization over `x` reusing `workspace`.
///
/// Returns `(status_code, final_fx)`.
pub fn lbfgs_optimize<F, S, P>(
    x: &mut [f64],
    param: &LtScanLbfgsParams,
    workspace: &mut LbfgsWorkspace,
    eval: &mut F,
    mut stepbound: Option<&mut S>,
    mut progress: Option<&mut P>,
) -> (i32, f64)
where
    F: FnMut(&[f64], &mut [f64]) -> f64,
    S: FnMut(&[f64], &[f64]) -> f64,
    P: FnMut(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
{
    let n = x.len();
    if n == 0 {
        return (LBFGSERR_INVALID_N, 0.0);
    }
    if param.mem_size <= 0 {
        return (LBFGSERR_INVALID_MEMSIZE, 0.0);
    }
    if param.g_epsilon < 0.0 {
        return (LBFGSERR_INVALID_GEPSILON, 0.0);
    }
    if param.past < 0 {
        return (LBFGSERR_INVALID_TESTPERIOD, 0.0);
    }
    if param.delta < 0.0 {
        return (LBFGSERR_INVALID_DELTA, 0.0);
    }
    if param.min_step < 0.0 {
        return (LBFGSERR_INVALID_MINSTEP, 0.0);
    }
    if param.max_step < param.min_step {
        return (LBFGSERR_INVALID_MAXSTEP, 0.0);
    }
    if param.f_dec_coeff < 0.0 {
        return (LBFGSERR_INVALID_FDECCOEFF, 0.0);
    }
    if param.s_curv_coeff <= param.f_dec_coeff || 1.0 <= param.s_curv_coeff {
        return (LBFGSERR_INVALID_SCURVCOEFF, 0.0);
    }
    if param.xtol < 0.0 {
        return (LBFGSERR_INVALID_XTOL, 0.0);
    }
    if param.max_linesearch <= 0 {
        return (LBFGSERR_INVALID_MAXLINESEARCH, 0.0);
    }

    let m = param.mem_size as usize;
    let past = param.past as usize;
    workspace.prepare(n, m, past);

    let mut fx = eval(x, &mut workspace.g[..n]);
    if past > 0 {
        workspace.pf[0] = fx;
    }

    vecncpy(&mut workspace.d[..n], &workspace.g[..n]);

    let mut xnorm = vec2norm(x);
    let mut gnorm = vec2norm(&workspace.g[..n]);
    if xnorm < 1.0 {
        xnorm = 1.0;
    }
    if gnorm / xnorm <= param.g_epsilon {
        return (LBFGS_ALREADY_MINIMIZED, fx);
    }

    let mut step = 1.0 / vec2norm(&workspace.d[..n]);
    let mut k = 1usize;
    let mut end = 0usize;
    let ret: i32;

    loop {
        workspace.xp[..n].copy_from_slice(x);
        workspace.gp[..n].copy_from_slice(&workspace.g[..n]);

        let step_min = param.min_step;
        let mut step_max = param.max_step;
        if let Some(ref mut sb) = stepbound {
            let dyn_max = sb(&workspace.xp[..n], &workspace.d[..n]);
            step_max = if dyn_max < param.max_step {
                dyn_max
            } else {
                param.max_step
            };
            if step >= step_max {
                step = step_max / 2.0;
            }
        }

        let ls = if param.line_search_mode == LBFGS_LINESEARCH_LEWIS_OVERTON {
            line_search_lewis_overton(
                x,
                &mut fx,
                &mut workspace.g[..n],
                &workspace.d[..n],
                &mut step,
                &workspace.xp[..n],
                step_min,
                step_max,
                param,
                eval,
                &mut progress,
            )
        } else {
            line_search_morethuente(
                x,
                &mut fx,
                &mut workspace.g[..n],
                &workspace.d[..n],
                &mut step,
                &workspace.xp[..n],
                step_min,
                step_max,
                param,
                eval,
                &mut progress,
            )
        };

        if ls < 0 {
            x.copy_from_slice(&workspace.xp[..n]);
            workspace.g[..n].copy_from_slice(&workspace.gp[..n]);
            ret = ls;
            break;
        }

        xnorm = vec2norm(x);
        gnorm = vec2norm(&workspace.g[..n]);
        if xnorm < 1.0 {
            xnorm = 1.0;
        }
        if gnorm / xnorm <= param.g_epsilon {
            ret = LBFGS_CONVERGENCE;
            break;
        }

        if past > 0 {
            if past <= k {
                let rate = (workspace.pf[k % past] - fx) / fx;
                if rate.abs() < param.delta {
                    ret = LBFGS_STOP;
                    break;
                }
            }
            workspace.pf[k % past] = fx;
        }

        if param.max_iterations != 0 && (param.max_iterations as usize) < k + 1 {
            ret = LBFGSERR_MAXIMUMITERATION;
            break;
        }

        let slot = end * n;
        vecdiff(&mut workspace.lm_s[slot..slot + n], x, &workspace.xp[..n]);
        vecdiff(
            &mut workspace.lm_y[slot..slot + n],
            &workspace.g[..n],
            &workspace.gp[..n],
        );
        let ys = vecdot(
            &workspace.lm_y[slot..slot + n],
            &workspace.lm_s[slot..slot + n],
        );
        let yy = vecdot(
            &workspace.lm_y[slot..slot + n],
            &workspace.lm_y[slot..slot + n],
        );
        workspace.lm_ys[end] = ys;

        let bound = if m <= k { m } else { k };
        k += 1;
        end = (end + 1) % m;

        vecncpy(&mut workspace.d[..n], &workspace.g[..n]);

        let mut j = end;
        for _ in 0..bound {
            j = (j + m - 1) % m;
            let jslot = j * n;
            let alpha =
                vecdot(&workspace.lm_s[jslot..jslot + n], &workspace.d[..n]) / workspace.lm_ys[j];
            workspace.lm_alpha[j] = alpha;
            vecadd(&mut workspace.d[..n], &workspace.lm_y[jslot..jslot + n], -alpha);
        }

        vecscale(&mut workspace.d[..n], ys / yy);

        for _ in 0..bound {
            let jslot = j * n;
            let beta =
                vecdot(&workspace.lm_y[jslot..jslot + n], &workspace.d[..n]) / workspace.lm_ys[j];
            let coeff = workspace.lm_alpha[j] - beta;
            vecadd(&mut workspace.d[..n], &workspace.lm_s[jslot..jslot + n], coeff);
            j = (j + 1) % m;
        }

        step = 1.0;
    }

    (ret, fx)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cubic_fallback_keeps_trial_inside_bracket() {
        // Exact regression from tests/nav/cpp/test_scan_refine_solver.cpp.
        let mut x = 0.0_f64;
        let mut fx = 0.024790567639842942_f64;
        let mut dx = -0.020584614952887565_f64;
        let mut y = 1.0_f64;
        let mut fy = 0.1_f64;
        let mut dy = 0.1_f64;
        let mut trial = 0.032369093694582435_f64;
        let mut value = 0.024134902879559637_f64;
        let mut derivative = -0.01992933171757719_f64;
        let mut bracketed = 1i32;

        let status = update_trial_interval(
            &mut x,
            &mut fx,
            &mut dx,
            &mut y,
            &mut fy,
            &mut dy,
            &mut trial,
            &mut value,
            &mut derivative,
            0.0,
            1.0,
            &mut bracketed,
        );
        assert_eq!(status, 0);
        assert!(trial > x, "trial={trial} should exceed x={x}");
        assert!(trial < y, "trial={trial} should stay below y={y}");
    }

    #[test]
    fn rosenbrock_converges_morethuente_and_lewis_overton() {
        for mode in [LBFGS_LINESEARCH_MORETHUENTE, LBFGS_LINESEARCH_LEWIS_OVERTON] {
            let mut x = [-1.2_f64, 1.0, -1.2, 1.0];
            let mut params = LtScanLbfgsParams::default();
            params.g_epsilon = 1e-8;
            params.max_iterations = 200;
            params.line_search_mode = mode;
            let mut ws = LbfgsWorkspace::new();

            let mut eval = |xv: &[f64], g: &mut [f64]| -> f64 {
                let mut f = 0.0;
                for i in (0..xv.len()).step_by(2) {
                    let t1 = 1.0 - xv[i];
                    let t2 = 10.0 * (xv[i + 1] - xv[i] * xv[i]);
                    g[i + 1] = 20.0 * t2;
                    g[i] = -2.0 * (xv[i] * g[i + 1] + t1);
                    f += t1 * t1 + t2 * t2;
                }
                f
            };

            let (rc, fx) = lbfgs_optimize::<_, fn(&[f64], &[f64]) -> f64, fn(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32>(
                &mut x,
                &params,
                &mut ws,
                &mut eval,
                None,
                None,
            );
            assert_eq!(rc, LBFGS_CONVERGENCE, "mode={mode}");
            assert!(fx < 1e-12, "mode={mode}, fx={fx}");
            for &xi in &x {
                assert!((xi - 1.0).abs() < 1e-5, "mode={mode}, xi={xi}");
            }
        }
    }

    #[test]
    fn early_exit_cancels_and_reverts_last_accepted_point() {
        let mut x = [5.0_f64, -3.0];
        let mut params = LtScanLbfgsParams::default();
        params.max_iterations = 50;
        let mut ws = LbfgsWorkspace::new();
        let mut eval_calls = 0usize;

        let mut eval = |xv: &[f64], g: &mut [f64]| -> f64 {
            eval_calls += 1;
            g[0] = 2.0 * xv[0];
            g[1] = 2.0 * xv[1];
            xv[0] * xv[0] + xv[1] * xv[1]
        };
        let mut progress =
            |_xv: &[f64], _g: &[f64], _fx: f64, _xn: f64, _gn: f64, _stp: f64, _n: i32, _k: i32, _ls: i32| -> i32 {
                1
            };

        let (rc, _) = lbfgs_optimize::<_, fn(&[f64], &[f64]) -> f64, _>(
            &mut x,
            &params,
            &mut ws,
            &mut eval,
            None,
            Some(&mut progress),
        );
        assert_eq!(rc, LBFGSERR_CANCELED);
        assert_eq!(x, [5.0, -3.0]);
        assert_eq!(eval_calls, 1);
    }
}
