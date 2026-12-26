"""Auto-PID for DangyDrv. The GUI orchestrates, the firmware only executes CAL_STEP / CAL_MOVE.

Procedure:
  1. Check    : find the deadband (smallest duty that turns the shaft) in both directions, check encoder direction
  2. Identify : duty steps +A / 0 / -A / 0, fit the model
        v[k+1] = a v[k] + b u[k] - c sgn(v[k])      (v: deg/s output shaft, u: duty)
     -> K = b/(1-a) [deg/s/duty], tau = -Ts/ln(a), friction F = c/b [duty]
     then refine (K, tau, F) by re-simulating the ANGLE and minimising the angle error.
  3. Compute gains:
        velocity PI (IMC, lambda = tau/2):  Kp = tau/(K lambda), Ki = 1/(K lambda)
        position PID with a multiple pole at -p for theta/u = K/(s(tau s+1)):
            Kp = 3 p^2 tau / K,  Ki = p^3 tau / K,  Kd = (3 p tau - 1) / K
  4. Verify: ZERO, move to 45/90/135/180 deg. Pass when |error| <= POS_TOL counts
     continuously for the last 200 ms (option A). On failure -> reduce p by 30 %, up to N attempts.
  5. Save: CAL_END(1) (TUNED = 1, Calib LED on). Failure -> CAL_END(2).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np

from .device import Device


# ======================================================================
#  Computation (no device needed, can be tested standalone)
# ======================================================================
@dataclass
class Model:
    K: float          # deg/s / duty
    tau: float        # s
    F: float          # friction duty (Coulomb)
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0
    r2_vel: float = 0.0
    rms_pos_deg: float = 0.0

    def tf_str(self) -> str:
        return f"θ(s)/u(s) = {self.K:.1f} / ( s · ({self.tau:.4f}·s + 1) )"


def _sgn(x: np.ndarray, eps: float) -> np.ndarray:
    return np.where(x > eps, 1.0, np.where(x < -eps, -1.0, 0.0))


def simulate(model_abc: tuple[float, float, float], u: np.ndarray, v0: float, Ts: float):
    """Simulate the discrete model with friction (sticks when |b u| <= c and v = 0)."""
    a, b, c = model_abc
    n = len(u)
    v = np.zeros(n)
    v[0] = v0
    for k in range(n - 1):
        vk = v[k]
        if vk == 0.0 and abs(b * u[k]) <= c:
            v[k + 1] = 0.0
            continue
        s = math.copysign(1.0, vk) if vk != 0.0 else math.copysign(1.0, u[k])
        nv = a * vk + b * u[k] - c * s
        if vk != 0.0 and nv * vk < 0.0 and abs(b * u[k]) <= c:
            nv = 0.0
        v[k + 1] = nv
    theta = np.concatenate(([0.0], np.cumsum(v[:-1]) * Ts))
    return v, theta


def _nelder_mead(f, x0, step, iters=120):
    n = len(x0)
    pts = [np.array(x0, float)]
    for i in range(n):
        x = np.array(x0, float)
        x[i] += step[i]
        pts.append(x)
    vals = [f(p) for p in pts]
    for _ in range(iters):
        order = np.argsort(vals)
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        c = np.mean(pts[:-1], axis=0)
        xr = c + (c - pts[-1]); fr = f(xr)
        if fr < vals[0]:
            xe = c + 2 * (c - pts[-1]); fe = f(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = c + 0.5 * (pts[-1] - c); fc = f(xc)
            if fc < vals[-1]:
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, len(pts)):
                    pts[i] = pts[0] + 0.5 * (pts[i] - pts[0])
                    vals[i] = f(pts[i])
    i = int(np.argmin(vals))
    return pts[i], vals[i]


def fit_model(pos_deg: np.ndarray, vel_dps: np.ndarray, duty: np.ndarray, Ts: float) -> Model:
    """Fit the model from a CAL_STEP log."""
    v, u = vel_dps, duty
    eps = max(1e-3, 0.02 * float(np.max(np.abs(v))))
    s = _sgn(v[:-1], eps)
    s = np.where(s == 0.0, _sgn(u[:-1], 1e-6) * (np.abs(v[:-1]) > 0), s)
    X = np.column_stack([v[:-1], u[:-1], -s])
    y = v[1:]
    mask = (np.abs(v[:-1]) > eps) | (np.abs(v[1:]) > eps)
    coef, *_ = np.linalg.lstsq(X[mask], y[mask], rcond=None)
    a, b, c = (float(x) for x in coef)
    a = min(max(a, 1e-4), 0.99999)
    c = max(c, 0.0)
    if b <= 0:
        raise ValueError("fit failed: coefficient b ≤ 0 (check encoder / motor direction)")

    pred = X @ np.array([a, b, c])
    ss_res = float(np.sum((y[mask] - pred[mask]) ** 2))
    ss_tot = float(np.sum((y[mask] - np.mean(y[mask])) ** 2)) or 1.0

    # refine on the angle: parameterised by (K, tau, F)
    th_meas = pos_deg - pos_deg[0]

    def abc_from(p):
        K, tau, F = p
        tau = max(tau, 1e-4)
        aa = math.exp(-Ts / tau)
        bb = K * (1.0 - aa)
        return aa, bb, max(F, 0.0) * bb

    def cost(p):
        if p[0] <= 0 or p[1] <= 1e-4 or p[2] < 0:
            return 1e18
        _, th = simulate(abc_from(p), u, v[0], Ts)
        return float(np.mean((th - th_meas) ** 2))

    K0 = b / (1.0 - a)
    tau0 = -Ts / math.log(a)
    F0 = c / b
    p0 = np.array([K0, tau0, F0])
    c0 = cost(p0)
    p1, c1 = _nelder_mead(cost, p0, [0.1 * K0, 0.2 * tau0, 0.01 + 0.2 * F0])
    if c1 < c0:
        K0, tau0, F0 = (float(x) for x in p1)
        c0 = c1
    aa, bb, cc = abc_from((K0, tau0, F0))
    return Model(K=K0, tau=tau0, F=F0, a=aa, b=bb, c=cc,
                 r2_vel=1.0 - ss_res / ss_tot, rms_pos_deg=math.sqrt(c0))


@dataclass
class Gains:
    vel_kp: float
    vel_ki: float
    pos_kp: float
    pos_ki: float
    pos_kd: float
    friction: float
    p: float          # rad/s, position loop bandwidth


def compute_gains(m: Model, p: float, deadband: Optional[float] = None) -> Gains:
    lam = max(m.tau / 2.0, 0.01)
    p = max(p, 1.05 / (3.0 * m.tau))                 # ensure Kd >= 0
    return Gains(
        vel_kp=m.tau / (m.K * lam),
        vel_ki=1.0 / (m.K * lam),
        pos_kp=3.0 * p * p * m.tau / m.K,
        pos_ki=p ** 3 * m.tau / m.K,
        pos_kd=(3.0 * p * m.tau - 1.0) / m.K,
        # friction compensation: use the smaller of the fitted friction and the measured deadband (avoids overshoot/oscillation around the target)
        friction=min(0.8 * m.F, 0.6 * deadband if deadband else 0.8 * m.F, 0.3),
        p=p,
    )


@dataclass
class VerifyResult:
    target_deg: float
    final_counts: int
    target_counts: float
    err_counts: float
    err_deg: float
    err_pct: float
    overshoot_deg: float
    settle_ms: Optional[float]
    hold_ok: bool
    passed: bool


def evaluate_move(target_deg: float, start_deg: float, log_counts: np.ndarray, final_counts: int,
                  cpr: float, sample_ms: float, tol_counts: float, hold_ms: float = 200.0) -> VerifyResult:
    tc = target_deg / 360.0 * cpr
    err = log_counts - tc
    within = np.abs(err) <= tol_counts + 1e-9
    n_hold = max(1, int(round(hold_ms / sample_ms)))
    hold_ok = len(within) >= n_hold and bool(np.all(within[-n_hold:]))
    settle = None
    if within[-1]:
        idx = len(within) - 1
        while idx > 0 and within[idx - 1]:
            idx -= 1
        settle = idx * sample_ms
    direction = 1.0 if target_deg >= start_deg else -1.0
    over = float(np.max((log_counts - tc) * direction)) if len(log_counts) else 0.0
    e = final_counts - tc
    return VerifyResult(
        target_deg=target_deg, final_counts=int(final_counts), target_counts=tc,
        err_counts=e, err_deg=e * 360.0 / cpr,
        err_pct=abs(e * 360.0 / cpr) / abs(target_deg) * 100.0 if target_deg else 0.0,
        overshoot_deg=max(0.0, over) * 360.0 / cpr, settle_ms=settle, hold_ok=hold_ok,
        passed=hold_ok and abs(e) <= tol_counts + 1e-9,
    )


# ======================================================================
#  Runner on the device
# ======================================================================
@dataclass
class TuneConfig:
    targets: tuple = (45.0, 90.0, 135.0, 180.0)
    max_attempts: int = 4
    p_factor: float = 1.5          # initial p = p_factor / tau
    p_shrink: float = 0.7
    sysid_sample_ms: int = 2
    move_sample_ms: int = 5
    hold_ms: float = 200.0


@dataclass
class TuneCallbacks:
    log: Callable[[str], None] = lambda s: None
    stage: Callable[[str, int], None] = lambda name, pct: None
    sysid: Callable[[dict], None] = lambda d: None
    model: Callable[[Model], None] = lambda m: None
    gains: Callable[[Gains, int], None] = lambda g, attempt: None
    verify: Callable[[VerifyResult, int], None] = lambda r, attempt: None
    move_trace: Callable[[dict], None] = lambda d: None
    finished: Callable[[bool, str], None] = lambda ok, msg: None


class AutoTuner:
    def __init__(self, dev: Device, cb: TuneCallbacks, cfg: Optional[TuneConfig] = None):
        self.dev = dev
        self.cb = cb
        self.cfg = cfg or TuneConfig()
        self.stop_evt = threading.Event()
        self._ka_stop = threading.Event()
        self.thread: Optional[threading.Thread] = None
        self.result_ok = False

    # ---- control ----
    def start(self) -> None:
        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._run_safe, daemon=True, name="autotune")
        self.thread.start()

    def abort(self) -> None:
        self.stop_evt.set()

    def _check_stop(self) -> None:
        if self.stop_evt.is_set():
            raise InterruptedError("cancelled by user")

    def _keepalive(self) -> None:
        while not self._ka_stop.wait(0.3):
            try:
                self.dev.heartbeat()
            except Exception:
                pass

    def _run_safe(self) -> None:
        ka = threading.Thread(target=self._keepalive, daemon=True)
        self._ka_stop.clear()
        ka.start()
        try:
            ok, msg = self._run()
        except InterruptedError as e:
            ok, msg = False, f"Cancelled: {e}"
            self._end(0)
        except Exception as e:
            ok, msg = False, f"Error: {e}"
            self._end(0)
        finally:
            self._ka_stop.set()
        self.result_ok = ok
        self.cb.finished(ok, msg)

    def _end(self, result: int) -> None:
        try:
            self.dev.cal_end(result)
        except Exception:
            pass

    def _step_log(self, duty: float, dur_ms: int, sample_ms: int, append: bool):
        self.dev.cal_step(duty, dur_ms, sample_ms, append)
        self.dev.cal_wait(stop=self.stop_evt, timeout=dur_ms / 1000.0 + 5.0)

    # ---- procedure ----
    def _run(self) -> tuple[bool, str]:
        d, cb, cfg = self.dev, self.cb, self.cfg
        cpr = d.param_get("CPR")
        tol = d.param_get("POS_TOL")
        cal_max = d.param_get("CAL_DUTY_MAX")
        c2d = 360.0 / cpr

        cb.stage("Check", 2)
        d.cal_begin()
        cb.log(f"Entered CALIB. CPR = {cpr:.0f} counts/rev ({c2d:.4f}°/count), pass threshold ±{tol:.0f} counts")

        # ---------- 1. deadband + encoder direction ----------
        dead = {}
        flips = 0
        for sign in (1.0, -1.0):
            found = None
            dval = 0.02
            while dval <= min(0.5, cal_max) + 1e-9:
                self._check_stop()
                self._step_log(sign * dval, 150, 5, False)
                log = d.cal_read_all()
                moved = log[-1][0] - log[0][0]
                if abs(moved) >= 3:
                    if moved * sign < 0:
                        flips += 1
                        if flips > 1:
                            raise RuntimeError("encoder direction is unstable, check the encoder wiring")
                        cur = d.param_get("ENC_INV")
                        d.param_set("ENC_INV", 0.0 if cur > 0.5 else 1.0)
                        cb.log("Encoder runs opposite to the motor → inverting ENC_INV and checking again")
                        continue
                    found = dval
                    break
                dval += 0.02
            if found is None:
                raise RuntimeError("motor does not turn as duty increases (check motor / encoder wiring)")
            dead[sign] = found
            cb.log(f"Deadband, direction {'+' if sign > 0 else '−'}: duty ≈ {found:.2f}")
            self._step_log(0.0, 300, 5, False)
        cb.stage("Check", 12)

        # ---------- 2. identification ----------
        cb.stage("Identify transfer function", 15)
        A = min(cal_max, max(0.6, max(dead.values()) + 0.25))
        Ts_ms = cfg.sysid_sample_ms
        seq = [(A, 800), (0.0, 400), (-A, 800), (0.0, 400)]
        for i, (duty, ms) in enumerate(seq):
            self._check_stop()
            self._step_log(duty, ms, Ts_ms, i > 0)
            cb.stage("Identify transfer function", 15 + 6 * (i + 1))
        log = np.array(d.cal_read_all(), dtype=float)
        Ts = Ts_ms / 1000.0
        pos = log[:, 0] * c2d
        vel = log[:, 1] * c2d
        duty = log[:, 3] / 10000.0
        cb.log(f"Read {len(log)} samples ({len(log) * Ts_ms} ms)")
        m = fit_model(pos, vel, duty, Ts)
        cb.model(m)
        cb.log(f"Model: {m.tf_str()},  friction ≈ {m.F:.3f} duty,  velocity R² = {m.r2_vel:.3f},"
               f"  RMS angle error = {m.rms_pos_deg:.2f}°")
        v_model, _ = simulate((m.a, m.b, m.c), duty, vel[0], Ts)
        cb.sysid({"t": np.arange(len(log)) * Ts, "vel_meas_rpm": vel / 6.0,
                  "vel_model_rpm": v_model / 6.0, "duty": duty, "pos_deg": pos})
        cb.stage("Compute PID", 45)

        # ---------- 3-4. compute gains + verify ----------
        p = cfg.p_factor / m.tau
        for attempt in range(1, cfg.max_attempts + 1):
            self._check_stop()
            g = compute_gains(m, p, deadband=0.5 * (dead[1.0] + dead[-1.0]))
            cb.gains(g, attempt)
            cb.log(f"Attempt {attempt}: p = {g.p:.1f} rad/s → POS Kp={g.pos_kp:.4f} Ki={g.pos_ki:.4f} "
                   f"Kd={g.pos_kd:.5f}; VEL Kp={g.vel_kp:.5f} Ki={g.vel_ki:.4f}; friction comp. {g.friction:.3f}")
            for name, val in (("POS_KP", g.pos_kp), ("POS_KI", g.pos_ki), ("POS_KD", g.pos_kd),
                              ("VEL_KP", g.vel_kp), ("VEL_KI", g.vel_ki), ("FRICTION", g.friction)):
                d.param_set(name, val)

            self._step_log(0.0, 300, 5, False)
            d.zero()
            prev = 0.0
            results = []
            for i, tgt in enumerate(cfg.targets):
                self._check_stop()
                cb.stage(f"Verify {tgt:.0f}° (attempt {attempt})",
                         50 + int(45 * ((attempt - 1) * len(cfg.targets) + i) / (cfg.max_attempts * len(cfg.targets))))
                # time: travel (~250 deg/s) + 1.5 s settling + hold time
                dur = int(abs(tgt - prev) / 250.0 * 1000.0 + 1500 + cfg.hold_ms)
                d.cal_move(tgt, dur, cfg.move_sample_ms, False)
                st = d.cal_wait(stop=self.stop_evt, timeout=dur / 1000.0 + 5.0)
                mlog = np.array(d.cal_read_all(), dtype=float)
                r = evaluate_move(tgt, prev, mlog[:, 0], st.pos_counts, cpr, cfg.move_sample_ms, tol, cfg.hold_ms)
                cb.move_trace({"target": tgt, "t": np.arange(len(mlog)) * cfg.move_sample_ms / 1000.0,
                               "pos_deg": mlog[:, 0] * c2d, "attempt": attempt})
                cb.verify(r, attempt)
                cb.log(f"  {tgt:5.0f}°: final {r.final_counts} counts (target {r.target_counts:.1f}), "
                       f"error {r.err_counts:+.2f} counts = {r.err_deg:+.4f}° ({r.err_pct:.3f} %), "
                       f"overshoot {r.overshoot_deg:.2f}°, {'PASS' if r.passed else 'FAIL'}")
                results.append(r)
                prev = tgt
            d.cal_move(0.0, 2000, 10, False)
            d.cal_wait(stop=self.stop_evt, timeout=8.0)

            if all(r.passed for r in results):
                d.param_set("MODEL_K", m.K)
                d.param_set("MODEL_TAU", m.tau)
                cb.stage("Save", 98)
                d.cal_end(1)
                cb.stage("Done", 100)
                return True, (f"Auto-PID succeeded after {attempt} attempt(s). Saved to flash, Calib LED on.")
            p *= cfg.p_shrink
            cb.log("Not passed → reducing bandwidth by 30 % and retrying")

        d.cal_end(2)
        return False, f"Auto-PID failed after {cfg.max_attempts} attempt(s) (driver entered FAULT CALIB_FAIL)"
