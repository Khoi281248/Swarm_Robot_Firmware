#!/usr/bin/env python3
"""Fit a first-order-plus-delay speed model to step test CSVs and suggest PI gains.

    speed(s) / duty(s) :  v_ss * exp(-L s) / (tau s + 1)

The fit is done on the position (counts), which avoids differentiating the
quantised encoder signal.  Usage: ./fit_motor.py results/step_duty*.csv
"""
import math
import re
import sys

CONTROL_PERIOD = 0.010      # planned speed loop period [s]


def load(path):
    with open(path) as f:
        next(f)
        return [tuple(map(float, line.split(","))) for line in f]


def fit(t, x):
    """Least squares over (tau, L); the final speed v is solved for linearly."""
    def solve(tau, delay):
        shape = []
        for ti in t:
            s = ti - delay
            shape.append(s - tau * (1 - math.exp(-s / tau)) if s > 0 else 0.0)
        v = sum(a * b for a, b in zip(shape, x)) / sum(a * a for a in shape)
        err = sum((v * a - b) ** 2 for a, b in zip(shape, x))
        return err, v, tau, delay

    best = min(solve(i * 0.01, j * 0.005) for i in range(1, 51) for j in range(21))
    _, _, tau0, l0 = best
    best = min(solve(tau, delay)
               for tau in (tau0 + i * 0.0005 for i in range(-20, 21) if tau0 + i * 0.0005 > 0)
               for delay in (l0 + j * 0.0005 for j in range(-10, 11) if l0 + j * 0.0005 >= 0))
    err, v, tau, delay = best
    return v, tau, delay, math.sqrt(err / len(x))


def speed(rows, col, a, b):
    sel = [r for r in rows if a <= r[0] <= b]
    return (sel[-1][col] - sel[0][col]) / (sel[-1][0] - sel[0][0]) * 1000


results = {1: [], 2: []}
print("duty motor   v_ss[c/s]  tau[ms]  delay[ms]  fit_rms[c]  v 1-2s  v 4-5s")
for path in sys.argv[1:]:
    duty = int(re.search(r"duty(\d+)", path).group(1))
    rows = load(path)
    for col in (1, 2):
        if rows[-1][col] < 100:
            print(f"{duty:4d} {col:5d}   did not move")
            continue
        head = [r for r in rows if r[0] <= 1500]
        v, tau, delay, rms = fit([r[0] / 1000 for r in head], [r[col] for r in head])
        results[col].append((duty / 100, speed(rows, col, 2000, 5000), tau, delay))
        print(f"{duty:4d} {col:5d}   {v:9.0f}  {tau*1000:7.1f}  {delay*1000:9.1f}  {rms:10.1f}"
              f"  {speed(rows, col, 1000, 2000):6.0f}  {speed(rows, col, 4000, 5000):6.0f}")

for col, pts in results.items():
    if len(pts) < 2:
        continue
    # static map: speed = slope * (duty - offset)
    n = len(pts)
    mu = sum(p[0] for p in pts) / n
    mv = sum(p[1] for p in pts) / n
    slope = sum((p[0] - mu) * (p[1] - mv) for p in pts) / sum((p[0] - mu) ** 2 for p in pts)
    offset = mu - mv / slope
    tau = sum(p[2] for p in pts) / n
    delay = sum(p[3] for p in pts) / n
    theta = delay + CONTROL_PERIOD / 2
    print(f"\nmotor {col}: speed = {slope:.0f} * (duty - {offset:.3f}) c/s, "
          f"tau {tau*1000:.0f} ms, delay {delay*1000:.0f} ms")
    for err_label, duty, v in ((f"{p[0]:.2f}", p[0], p[1]) for p in pts):
        print(f"   duty {err_label}: measured {v:.0f}, line {slope * (duty - offset):.0f}")
    # SIMC PI rule, closed-loop time constant tc
    for name, tc in (("careful", tau), ("faster", max(tau / 2, theta))):
        kp = tau / (slope * (tc + theta))
        ti = min(tau, 4 * (tc + theta))
        print(f"   PI {name:7s}: Kp = {kp:.3g} duty per c/s, Ki = {kp / ti:.3g} duty per count, "
              f"Ti = {ti*1000:.0f} ms")
    print(f"   feedforward: duty = {offset:.3f} + v / {slope:.0f}   (v > 0)")
