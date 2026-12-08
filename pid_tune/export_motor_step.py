#!/usr/bin/env python3
"""Export open-loop steps from rest for the report's motor model figure, and
print the steady speed and time constant of each run.

    ./export_motor_step.py STEP60.csv STEP80.csv STEP100.csv OUT.csv

Speed: centred 20 ms count difference, every 20 ms (t = 10, 30, ... ms), for
the first 2 s. w_ss: mean over 1.5..2 s. tau_1: time at 63.2 % of w_ss
(linear interpolation on the 5 ms log).
"""
import math
import sys

COUNTS_PER_REV = 3900          # measured, 19498 counts for 5 wheel turns
TO_RAD = 2 * math.pi / COUNTS_PER_REV
HALF = 10                      # ms, half of the speed window
T_END = 2000                   # ms exported


def load(path):
    with open(path) as f:
        next(f)
        return {int(float(r[0])): (float(r[1]), float(r[2]))
                for r in (line.split(",") for line in f)}


def speed(log, c, t):
    return (log[t + HALF][c] - log[t - HALF][c]) * TO_RAD / (2 * HALF / 1000)


def model(log, c):
    w = [(t, speed(log, c, t)) for t in range(HALF, T_END - HALF + 1, 5)]
    tail = [v for t, v in w if t >= T_END - 500]
    ss = sum(tail) / len(tail)
    target = 0.632 * ss
    for (t0, v0), (t1, v1) in zip(w, w[1:]):
        if v1 >= target:
            # the speed at t is centred, so it belongs to t, not to the window end
            return ss, t0 + (target - v0) / (v1 - v0) * (t1 - t0)
    return ss, float("nan")


logs = [load(p) for p in sys.argv[1:4]]
duties = (60, 80, 100)
for d, log in zip(duties, logs):
    for c in (0, 1):
        ss, tau = model(log, c)
        print(f"duty {d:3d} %  motor {c + 1}: w_ss {ss:6.2f} rad/s  tau_1 {tau:5.1f} ms")

with open(sys.argv[4], "w") as f:
    cols = [f"m{c + 1}d{d}" for c in (0, 1) for d in duties]
    f.write("t," + ",".join(cols) + "\n")
    f.write("0," + ",".join("0.000" for _ in cols) + "\n")
    for t in range(HALF, T_END, 2 * HALF):
        f.write(f"{t / 1000:.3f}," + ",".join(
            f"{speed(log, c, t):.3f}" for c in (0, 1) for log in logs) + "\n")
