#!/usr/bin/env python3
"""Offline 1-D MODEL of the JTAC force-axis admittance loop under cycle overruns.

THIS IS A MODEL, NOT A SIMULATION RESULT: one Cartesian axis (tool +Z, the wall normal), a first-order position servo
for the arm, a spring-damper wall. No MuJoCo, no kinematics, no joint rate limits, no force limiter, no F/T noise.
It answers "which integrator / cap / reset choice is less fragile when the 100 Hz cycle overruns", not "what force
the robot will see".

Taken from the code:
  * gains: config/jtac_controller.yaml admittance mass/damping_ratio/stiffness, Z entry; D = 2 zeta sqrt(K M)
  * integrator: ros2_controllers AdmittanceRule, explicit Euler: a = (F - D v - K x) / M; v += a dt; x += v dt
  * biased wrench: F = target - F_contact (jtac_controller.cpp adds target_force to the F/T reading)
  * step cap: cappedIntegrationPeriod (integration_period.hpp); the plant still advances by the REAL period
  * clamp / runaway reset: clampCartesianOffset (offset > 5 x max_offset_m resets the integrator)
From the log (sim_launch.log of the 1 cm/s serpentine run `night-serp-noconn`, 226 'Overrun detected' lines over 1596 s):
  loop time ms min/median/p90/max 10.0 / 13.6 / 21.0 / 36.2, 13 above 24 ms (24.6 to 36.2), gaps between events
  median 1.2 s. Wall stiffness 20 kN/m: the MuJoCo contact (docs/ROADMAP.md: 10 N at 0.5 mm).
Usage: python3 tools/jtac_admittance_model.py [--seeds N] [--json]
"""
import argparse
import json
import math

import numpy as np

# Empirical overrun loop times (ms), quantiles of the log; sampled by inverse CDF with linear interpolation.
LOG_Q = [(0.0, 10.0), (0.25, 11.6), (0.5, 13.6), (0.75, 17.3), (0.9, 21.0), (0.94, 24.6), (1.0, 36.2)]
LOG_EVENTS_PER_S = 226 / 1596.0

M, K, ZETA = 8.0, 300.0, 6.0          # shipped Z gains
D = 2.0 * ZETA * math.sqrt(K * M)
TARGET_N = 10.0
KW, CW = 20000.0, 50.0                 # wall N/m, N s/m
TAU_SERVO = 0.02                       # arm position servo time constant (s), assumption
WALL = 0.0
REF_DEPTH = 0.010                      # reference ends 10 mm past the wall (assumption)
V_REF = 0.01                           # approach speed m/s
MAX_OFFSET = 0.05                      # clamp; runaway reset beyond 5x
PLANT_DT = 0.001
INJECT_RESET_T = 30.0   # post-reset scenario: reset forced at this time (any cause)
T_END = 60.0


def sample_overrun_ms(rng):
    u = rng.random()
    for (p0, v0), (p1, v1) in zip(LOG_Q, LOG_Q[1:]):
        if u <= p1:
            return v0 + (v1 - v0) * (u - p0) / (p1 - p0)
    return LOG_Q[-1][1]


def dt_schedule(scenario, rng, n_cycles):
    """Cycle durations (s). Nominal 10 ms."""
    dts = np.full(n_cycles, 0.010)
    if scenario == "nominal":
        return dts
    if scenario == "log":          # isolated overruns at the log's rate, x1
        rate = LOG_EVENTS_PER_S * 1.0
        burst = 1
    elif scenario == "busy":       # 20x the log's rate, bursts of 1..3 cycles
        rate = LOG_EVENTS_PER_S * 20.0
        burst = 3
    elif scenario == "longburst":  # a 15-cycle 24-36 ms burst about every 15 s
        i = 0
        while i < n_cycles:
            i += int(rng.exponential(1500))
            for j in range(15):
                if i + j < n_cycles:
                    dts[i + j] = rng.uniform(0.024, 0.036)
            i += 15
        return dts
    elif scenario == "burst":      # a 24-36 ms burst of 6 cycles about every 8 s
        i = 0
        while i < n_cycles:
            i += int(rng.exponential(800))
            for j in range(6):
                if i + j < n_cycles:
                    dts[i + j] = rng.uniform(0.024, 0.036)
            i += 6
        return dts
    else:
        raise ValueError(scenario)
    p = rate * 0.010
    i = 0
    while i < n_cycles:
        if rng.random() < p:
            for j in range(int(rng.integers(1, burst + 1))):
                if i + j < n_cycles:
                    dts[i + j] = sample_overrun_ms(rng) / 1000.0
            i += burst
        i += 1
    return dts


def step_admittance(x, v, f, dt, integrator):
    if integrator == "euler":
        a = (f - D * v - K * x) / M
        v = v + a * dt
        x = x + v * dt
    elif integrator == "semi_implicit":   # damping and spring implicit in v, then x with new v
        v = (v + dt * (f - K * x) / M) / (1.0 + dt * D / M)
        x = x + v * dt
    else:
        raise ValueError(integrator)
    return x, v


def run(variant, scenario, seed, reset_mode="reference", inject=False):
    rng = np.random.default_rng(seed)
    integrator, cap = variant
    n_cycles = int(T_END / 0.008) + 10
    dts = dt_schedule(scenario, rng, n_cycles)
    p = -0.02            # tool position along the wall normal (+ into the wall), starts 20 mm short
    pv = 0.0
    x = v = 0.0
    t = 0.0
    ref0 = -0.02
    times, forces = [], []
    resets = 0
    injected = False
    t_contact = None
    for dt in dts:
        if t >= T_END:
            break
        ref = min(ref0 + V_REF * t, REF_DEPTH)
        pen = max(p - WALL, 0.0)
        fc = KW * pen + (CW * pv if pen > 0 and pv > 0 else 0.0)
        step = dt if cap <= 0 else min(dt, cap)
        x, v = step_admittance(x, v, TARGET_N - fc, step, integrator)
        forced = inject and t >= INJECT_RESET_T and not injected
        if forced:
            injected = True
        if forced or not (math.isfinite(x) and abs(x) <= 5.0 * MAX_OFFSET):
            resets += 1
            if reset_mode == "reference":
                x, v = 0.0, 0.0
            else:    # reset_to_measured_contact: desired = current tool position, no velocity
                x, v = float(np.clip(p - ref, -MAX_OFFSET, MAX_OFFSET)), 0.0
        x_cl = max(-MAX_OFFSET, min(MAX_OFFSET, x))
        cmd = ref + x_cl
        if reset_mode == "reference" and False:
            pass
        # plant runs on the REAL period with the command held (zero-order hold)
        n = max(1, int(round(dt / PLANT_DT)))
        for _ in range(n):
            pen = max(p - WALL, 0.0)
            fc = KW * pen + (CW * pv if pen > 0 and pv > 0 else 0.0)
            pv = (cmd - p) / TAU_SERVO
            p += pv * PLANT_DT
            t += PLANT_DT
            times.append(t)
            forces.append(max(fc, 0.0))
        if t_contact is None and forces[-1] > 0.5:
            t_contact = t
    times = np.asarray(times)
    forces = np.asarray(forces)
    hold = times > (t_contact or 0.0) + 5.0
    fh = forces[hold]
    post = {}
    if inject:
        w = times > INJECT_RESET_T
        fp = forces[w]
        post = {"post_peak_N": float(fp.max()), "post_band": float(np.mean((fp >= 6) & (fp <= 14)))}
    return {
        **post,
        "peak_N": float(forces.max()),
        "peak_hold_N": float(fh.max()) if fh.size else float("nan"),
        "band_6_14": float(np.mean((fh >= 6.0) & (fh <= 14.0))) if fh.size else float("nan"),
        "resets": resets,
    }


VARIANTS = {
    "euler_nocap (no cap)": (("euler", 0.0), "reference"),
    "euler_cap15 (shipped)": (("euler", 0.015), "reference"),
    "euler_cap10": (("euler", 0.010), "reference"),
    "semi_implicit_nocap": (("semi_implicit", 0.0), "reference"),
    "semi_implicit_cap15": (("semi_implicit", 0.015), "reference"),
    "euler_nocap + reset_to_measured": (("euler", 0.0), "measured"),
    "euler_cap15 + reset_to_measured": (("euler", 0.015), "measured"),
    "semi_implicit_nocap + reset_to_measured": (("semi_implicit", 0.0), "measured"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()
    print(f"D = {D:.1f} N s/m; explicit-Euler damping bound dt < {2*M/D*1000:.1f} ms; "
          f"MODEL, not a simulator result; {args.seeds} seeds, {T_END:.0f} s each")
    out = {}
    print("\npost-reset (reset forced at 30 s while holding): worst post-reset peak / mean post-reset 6-14 N fraction of the following 30 s")
    for name, (var, rm) in VARIANTS.items():
        if var[0] == "euler" and var[1] == 0.010:
            continue
        rs = [run(var, "nominal", s, rm, inject=True) for s in range(2)]
        print(f"  {name:42s} {max(r['post_peak_N'] for r in rs):8.1f} N  band {100*np.mean([r['post_band'] for r in rs]):6.2f}%")
    for scenario in ("nominal", "log", "busy", "burst", "longburst"):
        print(f"\nscenario {scenario}: worst peak over seeds / mean peak / mean 6-14 N fraction (hold window) / mean resets")
        for name, (var, rm) in VARIANTS.items():
            rs = [run(var, scenario, s, rm) for s in range(args.seeds)]
            peak = max(r["peak_N"] for r in rs)
            mean_peak = float(np.mean([r["peak_N"] for r in rs]))
            band = float(np.mean([r["band_6_14"] for r in rs]))
            rst = float(np.mean([r["resets"] for r in rs]))
            out[(scenario, name)] = (peak, mean_peak, band, rst)
            print(f"  {name:42s} {peak:8.1f} N {mean_peak:8.1f} N  band {100*band:6.2f}%  resets {rst:5.1f}")
    if args.json:
        print(json.dumps({f"{a}|{b}": v for (a, b), v in out.items()}))


if __name__ == "__main__":
    main()
