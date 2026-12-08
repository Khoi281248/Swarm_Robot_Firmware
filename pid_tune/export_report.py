#!/usr/bin/env python3
"""Export a CL=3 run and the report's linear model for the report figure,
and print the step metrics of both with the same processing.

    ./export_report.py results/closed_loop/report_gains.csv ../../report/latex_port/data/pid_step.csv
"""
import math
import sys

TO_RAD = 2 * math.pi / 3900                    # measured counts per wheel turn
PROFILE = [(0, 3.0), (500, 5.0), (1500, 7.0), (2500, 9.0), (3500, 3.0), (5000, None)]
KP, KI, T, WIN = 0.4803, 25.16, 0.001, 5       # report gains, CL=3 window [steps]
K_PLANT, TAU = 6 * 7 * 1400 / 3900, 0.05      # K_h K_1 (K_1 = 2.51), tau_1 of the report
AVG = 5                                        # 10 ms rows, 50 ms mean


def setpoint(t_ms):
    return [v for t0, v in PROFILE[:-1] if t_ms >= t0][-1]


def simulate(n_ms, w0=3.0):
    """Linear model of the report from steady state at w0: wheel angle and duty."""
    a = math.exp(-T / TAU)
    w, u = w0, w0 / K_PLANT
    u_applied, e1, angle = u, 0.0, 0.0
    hist = [w0] * WIN
    angles, duties = [0.0], []
    for k in range(n_ms):
        target = K_PLANT * u_applied
        angle += target * T + (w - target) * TAU * (1 - a)
        w = a * w + (1 - a) * target
        hist = hist[1:] + [(angle - angles[-1]) / T]
        angles.append(angle)
        duties.append(u_applied)
        u_applied = u
        e = setpoint(k) - sum(hist) / WIN
        u = min(1.0, max(0.0, u + (KP + T * KI / 2) * e + (-KP + T * KI / 2) * e1))
        e1 = e
    return angles, duties


def smooth(x):
    return [sum(x[max(0, i - AVG + 1):i + 1]) / len(x[max(0, i - AVG + 1):i + 1])
            for i in range(len(x))]


def metrics(name, t, w, duty):
    for (t0, sp), (t1, _), prev in zip(PROFILE[1:-1], PROFILE[2:], [p[1] for p in PROFILE]):
        step = sp - prev
        idx = [i for i, ti in enumerate(t) if t0 < ti <= t1]
        over = max((w[i] - sp) * math.copysign(1, step) for i in idx) / abs(step) * 100
        settle = None
        for k, i in enumerate(idx):
            if all(abs(w[j] - sp) <= 0.05 * abs(step) for j in idx[k:]):
                settle = t[i] - t0
                break
        reach = next((t[i] - t0 for i in idx
                      if (w[i] - prev) / step >= 0.9), None)
        tail = [i for i in idx if t[i] > t1 - 400]
        err = sum(w[i] for i in tail) / len(tail) - sp
        sd = math.sqrt(sum((w[i] - sp - err) ** 2 for i in tail) / len(tail))
        print(f"  {name} {prev:4.1f}->{sp:4.1f}  over {over:5.1f} %  t90 {reach} ms"
              f"  settle {settle} ms  err {err:+.2f}  std {sd:.2f}"
              f"  duty {sum(duty[i] for i in tail) / len(tail):.3f}"
              f"  peak duty {max(duty[i] for i in idx):.3f}")


with open(sys.argv[1]) as f:
    next(f)
    rows = [tuple(map(float, line.split(","))) for line in f]
t = [r[0] for r in rows[1:]]
meas = [[(b[c] - a[c]) * TO_RAD / ((b[0] - a[0]) / 1000) for a, b in zip(rows, rows[1:])]
        for c in (1, 2)]
duty = [[r[c] for r in rows[:-1]] for c in (3, 4)]
angles, du = simulate(int(t[-1]))
model = [(angles[int(b[0])] - angles[int(a[0])]) / ((b[0] - a[0]) / 1000)
         for a, b in zip(rows, rows[1:])]
model_duty = [sum(du[int(a[0]):int(b[0])]) / (b[0] - a[0]) for a, b in zip(rows, rows[1:])]

series = [("m1", smooth(meas[0]), duty[0]), ("m2", smooth(meas[1]), duty[1]),
          ("model", smooth(model), model_duty)]
for name, w, d in series:
    metrics(name, t, w, d)
for c, w in enumerate(meas, 1):
    print(f"  raw 10 ms m{c}: " + " ".join(
        f"[{t0}-{t1}] max {max(v for ti, v in zip(t, w) if t0 < ti <= t1):.2f}"
        f" min {min(v for ti, v in zip(t, w) if t0 < ti <= t1):.2f}"
        for (t0, _), (t1, _) in zip(PROFILE, PROFILE[1:])))

with open(sys.argv[2], "w") as f:
    f.write("t,sp,m1,m2,model,d1,d2,dmodel\n")
    for i, ti in enumerate(t):
        f.write(f"{ti / 1000:.3f},{setpoint(ti - 1):.2f},"
                + ",".join(f"{s[1][i]:.3f}" for s in series) + ","
                + ",".join(f"{s[2][i]:.4f}" for s in series) + "\n")
