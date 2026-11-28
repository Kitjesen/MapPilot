// Copied API surface from SCAN-Planner commit 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// Implementation backed by `lingtu_nav_core` (`lbfgs.rs`, ABI v5).
#ifndef LBFGS_HPP
#define LBFGS_HPP

#include <cstdint>

#include "lingtu_nav_core.h"

namespace lbfgs {

enum {
  LBFGS_CONVERGENCE = 0,
  LBFGS_STOP,
  LBFGS_ALREADY_MINIMIZED,

  LBFGSERR_UNKNOWNERROR = -1024,
  LBFGSERR_LOGICERROR,
  LBFGSERR_CANCELED,
  LBFGSERR_INVALID_N,
  LBFGSERR_INVALID_MEMSIZE,
  LBFGSERR_INVALID_GEPSILON,
  LBFGSERR_INVALID_TESTPERIOD,
  LBFGSERR_INVALID_DELTA,
  LBFGSERR_INVALID_MINSTEP,
  LBFGSERR_INVALID_MAXSTEP,
  LBFGSERR_INVALID_FDECCOEFF,
  LBFGSERR_INVALID_SCURVCOEFF,
  LBFGSERR_INVALID_XTOL,
  LBFGSERR_INVALID_MAXLINESEARCH,
  LBFGSERR_OUTOFINTERVAL,
  LBFGSERR_INCORRECT_TMINMAX,
  LBFGSERR_ROUNDING_ERROR,
  LBFGSERR_MINIMUMSTEP,
  LBFGSERR_MAXIMUMSTEP,
  LBFGSERR_MAXIMUMLINESEARCH,
  LBFGSERR_MAXIMUMITERATION,
  LBFGSERR_WIDTHTOOSMALL,
  LBFGSERR_INVALIDPARAMETERS,
  LBFGSERR_INCREASEGRADIENT,
};

struct lbfgs_parameter_t {
  int mem_size;
  double g_epsilon;
  int past;
  double delta;
  int max_iterations;
  int max_linesearch;
  double min_step;
  double max_step;
  double f_dec_coeff;
  double s_curv_coeff;
  double xtol;
};

typedef double (*lbfgs_evaluate_t)(void *instance, const double *x, double *g, const int n);
typedef double (*lbfgs_stepbound_t)(void *instance, const double *xp, const double *d, const int n);
typedef int (*lbfgs_progress_t)(void *instance, const double *x, const double *g, const double fx,
                                const double xnorm, const double gnorm, const double step, int n,
                                int k, int ls);

struct lbfgs_workspace_t {
  LtScanLbfgsWorkspaceHandle *handle{nullptr};

  lbfgs_workspace_t() noexcept : handle(lt_scan_lbfgs_workspace_create()) {}
  ~lbfgs_workspace_t() noexcept { lt_scan_lbfgs_workspace_destroy(handle); }
  lbfgs_workspace_t(const lbfgs_workspace_t &) = delete;
  lbfgs_workspace_t &operator=(const lbfgs_workspace_t &) = delete;
  lbfgs_workspace_t(lbfgs_workspace_t &&other) noexcept : handle(other.handle) {
    other.handle = nullptr;
  }
  lbfgs_workspace_t &operator=(lbfgs_workspace_t &&other) noexcept {
    if (this != &other) {
      lt_scan_lbfgs_workspace_destroy(handle);
      handle = other.handle;
      other.handle = nullptr;
    }
    return *this;
  }
};

inline void lbfgs_load_default_parameters(lbfgs_parameter_t *param) {
  if (param == nullptr) return;
  LtScanLbfgsParams defaults{};
  lt_scan_lbfgs_default_params(&defaults);
  param->mem_size = defaults.mem_size;
  param->g_epsilon = defaults.g_epsilon;
  param->past = defaults.past;
  param->delta = defaults.delta;
  param->max_iterations = defaults.max_iterations;
  param->max_linesearch = defaults.max_linesearch;
  param->min_step = defaults.min_step;
  param->max_step = defaults.max_step;
  param->f_dec_coeff = defaults.f_dec_coeff;
  param->s_curv_coeff = defaults.s_curv_coeff;
  param->xtol = defaults.xtol;
}

inline int update_trial_interval(double *x, double *fx, double *dx, double *y, double *fy,
                                 double *dy, double *t, double *ft, double *dt, const double tmin,
                                 const double tmax, int *brackt) {
  std::int32_t b = brackt != nullptr ? static_cast<std::int32_t>(*brackt) : 0;
  const int rc = static_cast<int>(lt_scan_lbfgs_update_trial_interval(
      x, fx, dx, y, fy, dy, t, ft, dt, tmin, tmax, brackt != nullptr ? &b : nullptr));
  if (brackt != nullptr) *brackt = static_cast<int>(b);
  return rc;
}

inline int lbfgs_optimize(int n, double *x, double *ptr_fx, lbfgs_evaluate_t proc_evaluate,
                          lbfgs_stepbound_t proc_stepbound, lbfgs_progress_t proc_progress,
                          void *instance, lbfgs_parameter_t *param,
                          lbfgs_workspace_t *workspace = nullptr) {
  LtScanLbfgsParams rustParams{};
  lt_scan_lbfgs_default_params(&rustParams);
  if (param != nullptr) {
    rustParams.mem_size = param->mem_size;
    rustParams.g_epsilon = param->g_epsilon;
    rustParams.past = param->past;
    rustParams.delta = param->delta;
    rustParams.max_iterations = param->max_iterations;
    rustParams.max_linesearch = param->max_linesearch;
    rustParams.min_step = param->min_step;
    rustParams.max_step = param->max_step;
    rustParams.f_dec_coeff = param->f_dec_coeff;
    rustParams.s_curv_coeff = param->s_curv_coeff;
    rustParams.xtol = param->xtol;
    rustParams.line_search_mode = LT_SCAN_LBFGS_LINESEARCH_MORETHUENTE;
  }
  return static_cast<int>(lt_scan_lbfgs_optimize(
      static_cast<std::int32_t>(n), x, ptr_fx, proc_evaluate, proc_stepbound, proc_progress,
      instance, &rustParams, workspace != nullptr ? workspace->handle : nullptr));
}

inline const char *lbfgs_strerror(int err) {
  return lt_scan_lbfgs_strerror(static_cast<std::int32_t>(err));
}

}  // namespace lbfgs

#endif
