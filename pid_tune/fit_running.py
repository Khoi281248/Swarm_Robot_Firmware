#!/usr/bin/env python3
"""Fit the small-signal motor model from step-while-running tests.

    delta speed(s) / delta U(s) = K * exp(-L s) / (tau s + 1)

Input: CSVs from `BASE=<b> DUTY=<d> ./run.sh` (step at t = 0.5 s).
The pre-step speed is removed and the fit is done on position, like
fit_motor.py.  Speeds are converted to wheel rad/s (1400 counts/rev) and the
duty to volts with the 6 V motor rail.

    ./fit_running.py data/step_base*_duty*.csv
"""
import math
import re
import sys

COUNTS_PER_REV = 7 * 4 * 50     # 7 PPR Hall encoder, x4, 1:50 gearbox
V_MOTOR = 6.0                   # DRV8833 supply [V]
T_STEP = 0.5                    # step instant [s]
FIT_LEN = 1.5                   # fit window after the step [s]
TO_RAD = 2 * math.pi / COUNTS_PER_REV


def load(path):
    with open(path) as f:
        next(f)
        return [tuple(map(float, line.split(","))) for line in f]


def speed(rows, col, a, b):
    sel = [r for r in rows if a <= r[0] / 1000 <= b]
    return (sel[-1][col] - sel[0][col]) / (sel[-1][0] - sel[0][0]) * 1000


def fit(t, x):
    """Least squares over (tau, L); the speed change dv is solved linearly."""
    def solve(tau, delay):
        shape = [(s - tau * (1 - math.exp(-s / tau))) if (s := ti - delay) > 0 else 0.0
                 for ti in t]
        dv = sum(a * b for a, b in zip(shape, x)) / sum(a * a for a in shape)
        err = sum((dv * a - b) ** 2 for a, b in zip(shape, x))
        return err, dv, tau, delay

    _, _, tau0, l0 = min(solve(i * 0.005, j * 0.005) for i in range(1, 81) for j in range(11))
    err, dv, tau, delay = min(
        solve(tau, delay)
        for tau in (tau0 + i * 0.0005 for i in range(-10, 11) if tau0 + i * 0.0005 > 0)
        for delay in (l0 + j * 0.0005 for j in range(-10, 11) if l0 + j * 0.0005 >= 0))
    return dv, tau, delay, math.sqrt(err / len(x))


print("base->duty mot  w0[rad/s] w1[rad/s]  tau[ms] L[ms]  K[rad/s/V]  fit_rms[c]")
for path in sys.argv[1:]:
    base, duty = map(int, re.search(r"base(\d+)_duty(\d+)", path).groups())
    rows = load(path)
    du = (duty - base) / 100 * V_MOTOR
    for col in (1, 2):
        w0 = speed(rows, col, 0.1, T_STEP)          # counts/s before the step
        w1 = speed(rows, col, 3.0, 5.0)             # counts/s, settled
        p0 = next(r[col] for r in rows if r[0] / 1000 >= T_STEP)
        win = [r for r in rows if T_STEP <= r[0] / 1000 <= T_STEP + FIT_LEN]
        t = [r[0] / 1000 - T_STEP for r in win]
        x = [r[col] - p0 - w0 * ti for r, ti in zip(win, t)]
        dv, tau, delay, rms = fit(t, x)
        print(f"{base:4d}->{duty:<4d} {col:3d}  {w0 * TO_RAD:9.2f} {w1 * TO_RAD:9.2f}"
              f"  {tau * 1000:7.1f} {delay * 1000:5.1f}  {dv * TO_RAD / du:10.2f}  {rms:10.1f}")
