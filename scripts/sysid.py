#!/usr/bin/env python3
"""System identification for a multirotor from an ArduPilot DataFlash log.

Works on logs from a real vehicle or from the simulator, so the method can be
validated where the truth is known (sim) before it's trusted on hardware.

Estimates
  battery : V = E0 - k_ah * Ah_used - R * I                 (pack resistance R)
  thrust  : -AccZ = K * mean_i f(c_i) * V^2 + dl * vz + dq * vz|vz|
            f(c) = (1-e) c + e c^2   (ArduPilot's MOT_THST_EXPO form)
            K    = 4 T_max / (m V_ref^2), dl, dq = drag / mass
using BAT, RCOU, IMU, XKF1, CTUN and PARM. Only the thrust/mass ratio is
observable from IMU data; give --mass to turn K into newtons.

  python3 scripts/sysid.py flight.BIN [--mass 0.6] [--out fitted.params] [--truth sitl_default]

The --out file uses QuadParams' key=value format (examples/scenario --params).
"""
import argparse
import math
import sys

import numpy as np
from pymavlink import mavutil

TRUTH = {
    # what rust/ap-embed/src/quad.rs uses, for validation on simulated logs
    "sitl_default": dict(R=0.02 * 4 / 4, expo=0.65, K=4 * (3.0 * 9.80665 / 4 / 0.39) / (3.0 * (4 * 3.85) ** 2),
                         dl=0.3 / 3.0, dq=0.1 / 3.0),
    "indoor_18650": dict(R=0.02 * 2 / 1, expo=0.6, K=4 * (0.6 * 9.80665 / 4 / 0.45) / (0.6 * (2 * 3.85) ** 2),
                         dl=0.1 / 0.6, dq=0.03 / 0.6),
}


def load(path):
    log = mavutil.mavlink_connection(path)
    d = {k: [] for k in ("BAT", "RCOU", "IMU", "XKF1", "CTUN")}
    parms = {}
    while True:
        m = log.recv_match(type=list(d) + ["PARM"])
        if m is None:
            break
        t = m.get_type()
        if t == "PARM":
            parms[m.Name] = m.Value
            continue
        if t == "IMU" and m.I != 0:
            continue
        if t == "XKF1" and m.C != 0:
            continue
        d[t].append(m.to_dict())
    return d, parms


def series(rows, *fields):
    t = np.array([r["TimeUS"] for r in rows], dtype=float) * 1e-6
    return t, [np.array([r[f] for r in rows], dtype=float) for f in fields]


def fit_battery(d):
    t, (v, i, ah) = series(d["BAT"], "Volt", "Curr", "CurrTot")
    ah = ah / 1000.0
    m = i > 1.0  # under load only
    A = np.column_stack([np.ones(m.sum()), -ah[m], -i[m]])
    x, res, *_ = np.linalg.lstsq(A, v[m], rcond=None)
    rms = math.sqrt(float(np.mean((A @ x - v[m]) ** 2)))
    return dict(E0=x[0], k_ah=x[1], R=x[2], rms_v=rms, n=int(m.sum()))


def fit_thrust(d, parms, min_alt):
    tr, outs = series(d["RCOU"], "C1", "C2", "C3", "C4")
    pwm = np.column_stack(outs)
    pmin = parms.get("MOT_PWM_MIN", 0) or 1000
    pmax = parms.get("MOT_PWM_MAX", 0) or 2000
    smin, smax = parms.get("MOT_SPIN_MIN", 0.15), parms.get("MOT_SPIN_MAX", 0.95)
    lo, hi = pmin + smin * (pmax - pmin), pmin + smax * (pmax - pmin)
    c = np.clip((pwm - lo) / (hi - lo), 0, 1)

    ti, (accz,) = series(d["IMU"], "AccZ")
    tb, (volt,) = series(d["BAT"], "Volt")
    tk, (vd, roll, pitch) = series(d["XKF1"], "VD", "Roll", "Pitch")
    tc, (alt,) = series(d["CTUN"], "Alt")

    # average IMU over each RCOU interval (IMU is faster than RCOU)
    edges = np.concatenate([[tr[0] - 0.05], 0.5 * (tr[1:] + tr[:-1]), [tr[-1] + 0.05]])
    idx = np.searchsorted(ti, edges)
    az = np.array([accz[a:b].mean() if b > a else np.nan for a, b in zip(idx[:-1], idx[1:])])
    V = np.interp(tr, tb, volt)
    vz_e = np.interp(tr, tk, vd)
    rl, pt = np.radians(np.interp(tr, tk, roll)), np.radians(np.interp(tr, tk, pitch))
    vz = vz_e * np.cos(rl) * np.cos(pt)  # body-z component of vertical velocity (small-angle)
    h = np.interp(tr, tc, alt)

    m = (h > min_alt) & np.isfinite(az) & (c.min(axis=1) > 0.02)
    y = -az[m]
    best = None
    for e in np.linspace(0, 1, 201):
        f = ((1 - e) * c[m] + e * c[m] ** 2).mean(axis=1) * V[m] ** 2
        A = np.column_stack([f, vz[m], vz[m] * np.abs(vz[m])])
        x, *_ = np.linalg.lstsq(A, y, rcond=None)
        r = A @ x - y
        sse = float(r @ r)
        if best is None or sse < best[0]:
            best = (sse, e, x, A, r)
    sse, e, x, A, r = best
    n, p = A.shape
    s2 = sse / max(n - p, 1)
    cov = s2 * np.linalg.inv(A.T @ A)
    se = np.sqrt(np.diag(cov))
    # thrust-curve fit quality at hover: hover throttle implied by the fit
    return dict(expo=e, K=x[0], dl=x[1], dq=x[2], se_K=se[0], se_dl=se[1], se_dq=se[2],
                rms_acc=math.sqrt(sse / n), n=n, thst_hover_learned=d["CTUN"][-1]["ThH"] if d["CTUN"] else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--mass", type=float, help="vehicle mass, kg (to report thrust in N)")
    ap.add_argument("--min-alt", type=float, default=1.0, help="skip ground effect: use samples above this (m)")
    ap.add_argument("--out", help="write fitted params (QuadParams key=value)")
    ap.add_argument("--truth", choices=sorted(TRUTH), help="compare with the simulator's true values")
    a = ap.parse_args()

    d, parms = load(a.log)
    b = fit_battery(d)
    th = fit_thrust(d, parms, a.min_alt)
    print(f"log: {a.log}  ({len(d['RCOU'])} RCOU, {len(d['IMU'])} IMU, {len(d['BAT'])} BAT samples)")
    print("battery")
    print(f"  E0 (open-circuit at start)  {b['E0']:8.3f} V")
    print(f"  OCV slope                   {b['k_ah']:8.3f} V/Ah")
    print(f"  pack resistance R           {b['R'] * 1000:8.2f} mOhm   (fit rms {b['rms_v'] * 1000:.1f} mV, n={b['n']})")
    print("thrust (airborne samples)")
    print(f"  MOT_THST_EXPO-style expo e  {th['expo']:8.3f}")
    print(f"  K = 4 Tmax/(m Vref^2)       {th['K']:8.5f} ± {th['se_K']:.5f}  1/(s^2 V^2)")
    print(f"  vertical drag lin / mass    {th['dl']:8.4f} ± {th['se_dl']:.4f} 1/s")
    print(f"  vertical drag quad / mass   {th['dq']:8.4f} ± {th['se_dq']:.4f} 1/m")
    print(f"  fit rms                     {th['rms_acc']:8.3f} m/s^2   (n={th['n']})")
    if th["thst_hover_learned"] is not None:
        print(f"  ArduPilot learned hover thr {th['thst_hover_learned']:8.3f}")
    vref = b["E0"]
    if a.mass:
        print(f"  => Tmax per motor at {vref:.2f} V  {th['K'] * a.mass * vref ** 2 / 4:8.2f} N")

    if a.truth:
        t = TRUTH[a.truth]
        print(f"\nvalidation against simulator truth ({a.truth})")
        print(f"  {'param':10s} {'true':>10s} {'fitted':>10s} {'error':>8s}")
        for k, fit in [("R", b["R"]), ("expo", th["expo"]), ("K", th["K"]), ("dl", th["dl"]), ("dq", th["dq"])]:
            err = (fit - t[k]) / t[k] * 100
            print(f"  {k:10s} {t[k]:10.5f} {fit:10.5f} {err:7.1f}%")

    if a.out:
        with open(a.out, "w") as f:
            f.write(f"# fitted by sysid.py from {a.log}\n")
            f.write(f"pack_resistance_ohm = {b['R']:.6f}\n")
            f.write(f"thrust_expo = {th['expo']:.4f}\n")
            f.write(f"k_thrust = {th['K']:.6f}\n")
            f.write(f"drag_lin_z_per_kg = {th['dl']:.6f}\n")
            f.write(f"drag_quad_z_per_kg = {th['dq']:.6f}\n")
        print(f"\nwrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
