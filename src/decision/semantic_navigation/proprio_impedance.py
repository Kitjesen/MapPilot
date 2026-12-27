"""Strictly observable proprioceptive impedance estimator and Bayesian movability belief.

Infers effective mechanical resistance and wheel-body slip solely from actuator torques,
wheel velocities, odometry forward speed, IMU roll/pitch, and body height — zero ground-truth
contact arrays, object masses, or joint angles.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass(slots=True)
class ImpedanceSnapshot:
    """Instantaneous observable physical interaction reading."""

    tau_wheel_mean: float
    tau_leg_norm: float
    delta_tau_eff: float
    v_fwd: float
    slip_ratio: float
    resistance_hat: float
    tilt_deg: float
    body_z: float
    abort: bool
    reason: str


@dataclass(slots=True)
class BetaResistanceBelief:
    """Freshness-decayed Beta-Bernoulli movability belief coupled with EWMA resistance."""

    alpha: float = 2.6
    beta: float = 1.4
    alpha_prior: float = 2.6
    beta_prior: float = 1.4
    resistance_mean: float = 8.0
    resistance_var: float = 36.0
    updated_ts: float = 0.0
    half_life_s: float = 120.0
    immovable_half_life_s: float = 86400.0
    is_immovable: bool = False
    observations: int = 0

    def decayed_ab(self, now_ts: float) -> tuple[float, float]:
        age = max(0.0, float(now_ts) - float(self.updated_ts))
        hl = self.immovable_half_life_s if self.is_immovable else self.half_life_s
        decay = 2.0 ** (-age / max(1.0, hl))
        a_eff = self.alpha_prior + (self.alpha - self.alpha_prior) * decay
        b_eff = self.beta_prior + (self.beta - self.beta_prior) * decay
        return a_eff, b_eff

    def p_movable(self, now_ts: float) -> float:
        a_eff, b_eff = self.decayed_ab(now_ts)
        return max(0.02, min(0.98, a_eff / max(1e-6, a_eff + b_eff)))

    def expected_resistance(self, now_ts: float, r_prior: float = 8.0) -> float:
        age = max(0.0, float(now_ts) - float(self.updated_ts))
        hl = self.immovable_half_life_s if self.is_immovable else self.half_life_s
        decay = 2.0 ** (-age / max(1.0, hl))
        return decay * self.resistance_mean + (1.0 - decay) * r_prior

    def update(self, succeeded: bool, peak_resistance: float, now_ts: float) -> None:
        r_obs = max(0.0, min(250.0, float(peak_resistance)))
        if self.observations == 0:
            self.resistance_mean = r_obs
            self.resistance_var = 25.0
        else:
            # Fold elapsed TTL decay before accumulating new evidence so stale failures cannot revive.
            self.alpha, self.beta = self.decayed_ab(now_ts)
            prev = self.resistance_mean
            self.resistance_mean = 0.65 * prev + 0.35 * r_obs
            diff = r_obs - prev
            self.resistance_var = max(4.0, 0.70 * self.resistance_var + 0.30 * diff * diff)
        if succeeded:
            self.alpha += 1.5
            self.is_immovable = False
        else:
            # Strong negative update on verified high-resistance / locked contact.
            self.beta += 9.0 if r_obs >= 35.0 else 3.0
            self.is_immovable = r_obs >= 35.0 or self.beta >= self.alpha + 2.5
        self.observations += 1
        self.updated_ts = float(now_ts)

    def to_dict(self) -> dict[str, float | int | bool]:
        return {
            "alpha": round(self.alpha, 4),
            "beta": round(self.beta, 4),
            "resistance_mean": round(self.resistance_mean, 3),
            "resistance_var": round(self.resistance_var, 3),
            "updated_ts": round(self.updated_ts, 3),
            "is_immovable": bool(self.is_immovable),
            "observations": int(self.observations),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, object]) -> BetaResistanceBelief:
        return cls(
            alpha=float(raw.get("alpha", 2.6)),
            beta=float(raw.get("beta", 1.4)),
            resistance_mean=float(raw.get("resistance_mean", 8.0)),
            resistance_var=float(raw.get("resistance_var", 36.0)),
            updated_ts=float(raw.get("updated_ts", 0.0)),
            is_immovable=bool(raw.get("is_immovable", False)),
            observations=int(raw.get("observations", 0)),
        )


def expected_push_cost(
    belief: BetaResistanceBelief,
    push_path_m: float,
    detour_path_m: float | None,
    now_ts: float,
    *,
    c_probe: float = 0.8,
    c_push_base: float = 0.9,
    c_abort: float = 1.4,
    c_fall: float = 0.4,
    lambda_r: float = 0.06,
    rev_penalty: float = 0.6,
) -> tuple[bool, float, float]:
    """Compare expected push traversal cost against detour cost using Beta belief and resistance."""
    if detour_path_m is None or not math.isfinite(detour_path_m):
        if belief.is_immovable and belief.p_movable(now_ts) < 0.20:
            return False, math.inf, math.inf
        return True, push_path_m, math.inf
    p_mov = belief.p_movable(now_ts)
    r_eff = belief.expected_resistance(now_ts)
    c_push_eff = c_push_base + lambda_r * min(r_eff, 60.0)
    l_fail = detour_path_m + rev_penalty
    j_push = c_probe + p_mov * (push_path_m + c_push_eff) + (1.0 - p_mov) * (l_fail + c_abort) + c_fall
    j_detour = detour_path_m
    return (j_push < j_detour), j_push, j_detour


@dataclass(slots=True)
class ProprioImpedanceEstimator:
    """Online torque-slip impedance observer with self-calibrating free-walk baseline."""

    r_crit: float = 32.0
    slip_crit: float = 0.55
    imp_ticks_req: int = 4
    tilt_crit_deg: float = 13.0
    height_crit_m: float = 0.34
    odom_win_ticks: int = 8
    odom_disp_m: float = 0.025
    ewma_gamma: float = 0.82
    leg_weight: float = 0.25
    calib_min_samples: int = 16
    wheel_radius_est: float = 0.095
    # Internal state
    _cal_w: list[float] = field(default_factory=list)
    _cal_l: list[float] = field(default_factory=list)
    tau_w0: float = 5.2
    tau_l0: float = 24.0
    _calibrated: bool = False
    _num: float = 0.0
    _den: float = 0.5
    _imp_streak: int = 0
    _odom_anchor: tuple[float, float] | None = None
    _odom_ticks: int = 0
    _odom_stalls: int = 0
    peak_resistance: float = 0.0
    peak_leg_norm: float = 0.0
    peak_wheel_mean: float = 0.0

    def reset_probe(self, xy: tuple[float, float]) -> None:
        """Reset per-interaction accumulators while keeping learned free-walk baseline."""
        self._num = 0.0
        self._den = 0.5
        self._imp_streak = 0
        self._odom_anchor = (float(xy[0]), float(xy[1]))
        self._odom_ticks = 0
        self._odom_stalls = 0
        self.peak_resistance = 0.0
        self.peak_leg_norm = 0.0
        self.peak_wheel_mean = 0.0

    def observe_free_walk(
        self,
        tau_wheel: list[float] | tuple[float, ...] | object,
        tau_leg: list[float] | tuple[float, ...] | object,
        v_fwd: float,
        tilt_deg: float,
    ) -> None:
        """Update nominal free-walk torque baselines online during unobstructed transit."""
        if self._calibrated or v_fwd < 0.25 or tilt_deg > 5.0:
            return
        tw = _mean_abs(tau_wheel)
        tl = _l2_norm(tau_leg)
        # Skip zeroed startup frames so initial baseline reflects steady locomotion load.
        if tw < 0.25 or tl < 12.0:
            return
        self._cal_w.append(tw)
        self._cal_l.append(tl)
        if len(self._cal_w) >= self.calib_min_samples:
            self._cal_w.sort()
            self._cal_l.sort()
            mid = len(self._cal_w) // 2
            self.tau_w0 = max(1.0, self._cal_w[mid])
            self.tau_l0 = max(5.0, self._cal_l[mid])
            self._calibrated = True

    def step(
        self,
        *,
        xy: tuple[float, float],
        z: float,
        v_fwd: float,
        v_cmd: float,
        tilt_deg: float,
        wheel_vel: object,
        tau_wheel: object,
        tau_leg: object,
        active_probe: bool,
    ) -> ImpedanceSnapshot:
        """Update EWMA resistance and slip; trigger early abort on sustained high impedance."""
        tw = _mean_abs(tau_wheel)
        tl = _l2_norm(tau_leg)
        omega_w = _mean_abs(wheel_vel)
        if tl > self.peak_leg_norm:
            self.peak_leg_norm = tl
        if tw > self.peak_wheel_mean:
            self.peak_wheel_mean = tw

        dt_eff = max(0.0, tw - self.tau_w0) + self.leg_weight * max(0.0, tl - self.tau_l0)
        denom_v = max(float(v_cmd), self.wheel_radius_est * omega_w, 0.14)
        slip = max(0.0, min(1.0, 1.0 - max(0.0, float(v_fwd)) / denom_v))

        if active_probe:
            g = self.ewma_gamma
            self._num = g * self._num + dt_eff
            self._den = g * self._den + max(float(v_fwd), 0.04)
            r_hat = self._num / max(0.05, self._den)
            if r_hat > self.peak_resistance:
                self.peak_resistance = r_hat
        else:
            r_hat = dt_eff / max(float(v_fwd), 0.15)
            self._imp_streak = 0
            self._odom_stalls = 0
            self._odom_ticks = 0
            self._odom_anchor = (float(xy[0]), float(xy[1]))
            return ImpedanceSnapshot(
                tau_wheel_mean=tw,
                tau_leg_norm=tl,
                delta_tau_eff=dt_eff,
                v_fwd=float(v_fwd),
                slip_ratio=slip,
                resistance_hat=r_hat,
                tilt_deg=float(tilt_deg),
                body_z=float(z),
                abort=False,
                reason="",
            )

        # Safety-first early abort hierarchy: body drop/tilt -> high resistance + slip -> odom stall.
        if tilt_deg > self.tilt_crit_deg:
            return ImpedanceSnapshot(tw, tl, dt_eff, float(v_fwd), slip, r_hat, float(tilt_deg), float(z), True, "imu_tilt")
        if z < self.height_crit_m:
            return ImpedanceSnapshot(tw, tl, dt_eff, float(v_fwd), slip, r_hat, float(tilt_deg), float(z), True, "height_drop")

        if r_hat >= self.r_crit and slip >= self.slip_crit:
            self._imp_streak += 1
        else:
            self._imp_streak = max(0, self._imp_streak - 1)
        if self._imp_streak >= self.imp_ticks_req:
            return ImpedanceSnapshot(tw, tl, dt_eff, float(v_fwd), slip, r_hat, float(tilt_deg), float(z), True, "impedance_high")

        if self._odom_anchor is None:
            self._odom_anchor = (float(xy[0]), float(xy[1]))
            self._odom_ticks = 0
        self._odom_ticks += 1
        if self._odom_ticks >= self.odom_win_ticks:
            disp = math.hypot(xy[0] - self._odom_anchor[0], xy[1] - self._odom_anchor[1])
            self._odom_anchor = (float(xy[0]), float(xy[1]))
            self._odom_ticks = 0
            if disp < self.odom_disp_m:
                self._odom_stalls += 1
            else:
                self._odom_stalls = 0
            if self._odom_stalls >= 2:
                return ImpedanceSnapshot(tw, tl, dt_eff, float(v_fwd), slip, r_hat, float(tilt_deg), float(z), True, "odom_stall")

        return ImpedanceSnapshot(tw, tl, dt_eff, float(v_fwd), slip, r_hat, float(tilt_deg), float(z), False, "")


def _mean_abs(vec: object) -> float:
    vals = [abs(float(v)) for v in vec]  # type: ignore[union-attr]
    return sum(vals) / len(vals) if vals else 0.0


def _l2_norm(vec: object) -> float:
    s = 0.0
    for v in vec:  # type: ignore[union-attr]
        fv = float(v)
        s += fv * fv
    return math.sqrt(s)
