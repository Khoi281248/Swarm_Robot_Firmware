#!/usr/bin/env python3
"""Step metrics of closed-loop runs (CL=1 / CL=2 ./run.sh).

Speed is the encoder difference per 10 ms period (quantised to 0.45 rad/s)
averaged over 50 ms.  Per setpoint segment: overshoot, 5 % settling time
(on the 50 ms average), mean error and duty over the last 0.4 s.

    ./analyze_closed_loop.py data/closed_loop*.csv [--csv out.csv]
"""
import math
import sys

TO_RAD = 2 * math.pi / 1400
PROFILE = [(0, 9.0), (500, 13.0), (1500, 20.0), (2500, 28.0), (3500, 9.0)]
AVG = 5                     # samples in the moving average (50 ms)


def setpoint(t):
    return [v for t0, v in PROFILE if t >= t0][-1]


def load(path):
    with open(path) as f:
        next(f)
        rows = [tuple(map(float, line.split(","))) for line in f]
    out = []
    for r0, r1 in zip(rows, rows[1:]):
        dt = (r1[0] - r0[0]) / 1000
        out.append((r1[0], (r1[1] - r0[1]) * TO_RAD / dt, (r1[2] - r0[2]) * TO_RAD / dt,
                    r0[3], r0[4]))
    return out


def smooth(x):
    return [sum(x[max(0, i - AVG + 1):i + 1]) / len(x[max(0, i - AVG + 1):i + 1])
            for i in range(len(x))]


args = [a for a in sys.argv[1:] if not a.startswith("--")]
csv_out = sys.argv[sys.argv.index("--csv") + 1] if "--csv" in sys.argv else None
if csv_out:
    args = [a for a in args if a != csv_out]

series = {}
for path in args:
    rows = load(path)
    t = [r[0] for r in rows]
    print(f"\n{path}")
    print("  mot  step         overshoot  settle(5%)  mean err  duty(last 0.4 s)")
    for col in (1, 2):
        w = smooth([r[col] for r in rows])
        series[(path, col)] = (t, w)
        for (t0, sp), (t1, _) in zip(PROFILE[1:], PROFILE[2:] + [(5000, None)]):
            prev = setpoint(t0 - 1)
            step = sp - prev
            idx = [i for i, ti in enumerate(t) if t0 < ti <= t1]
            seg = [w[i] for i in idx]
            over = max((v - sp) * math.copysign(1, step) for v in seg) / abs(step) * 100
            settle = next((t[idx[k]] - t0 for k in range(len(seg))
                           if all(abs(v - sp) <= 0.05 * abs(step) for v in seg[k:])), None)
            tail = [i for i in idx if t[i] > t1 - 400]
            err = sum(w[i] for i in tail) / len(tail) - sp
            duty = sum(rows[i][col + 2] for i in tail) / len(tail)
            s = f"{settle:.0f} ms" if settle is not None else "   -"
            print(f"  {col:3d}  {prev:4.1f}->{sp:4.1f}  {over:7.1f} %  {s:>9s}"
                  f"  {err:+7.2f}   {duty:.2f}")

if csv_out:
    with open(csv_out, "w") as f:
        keys = list(series)
        f.write("t," + ",".join(f"sp" if i == 0 else f"w{i}" for i in range(1)) +
                "," + ",".join(f"w{i + 1}" for i in range(len(keys))) + "\n")
        t = series[keys[0]][0]
        for i, ti in enumerate(t):
            f.write(f"{ti / 1000:.3f},{setpoint(ti):.1f}," +
                    ",".join(f"{series[k][1][i]:.3f}" for k in keys) + "\n")
    print(f"\nwrote {csv_out}: columns w1..w{len(series)} = " +
          ", ".join(f"{p.split('/')[-1]}:m{c}" for p, c in series))
