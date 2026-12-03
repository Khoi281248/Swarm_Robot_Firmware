#!/usr/bin/env python3
"""Nonlinear check of fixed vs gain-scheduled speed PID on the measured motor.

Plant (one wheel, from the step tests on 2026-12-03, wheels off the ground):
    d omega/dt = (omega_ss(duty) - omega) / tau(omega)
omega_ss(duty) is the measured static map, tau(omega) is interpolated between
the running-step fits.  Below the running threshold (~33 % duty) the motor
stops.  Loop as in tune_pid.py: PID -> z^-1 -> duty, T = 10 ms, duty in [0, 1].

    ./sim_schedule.py [tc_ms]
"""
import math
import sys

from tune_pid import PLANTS, T, design

# static map duty -> wheel speed [rad/s] (step from rest + running tests)
MAP = [(0.33, 1.9), (0.40, 5.5), (0.50, 9.0), (0.55, 10.3), (0.60, 11.3),
       (0.65, 12.9), (0.80, 20.6), (0.85, 24.3), (1.00, 32.6)]
# tau at the middle speed of each running-step band
TAU = [(7.9, 0.301), (11.0, 0.214), (16.8, 0.087), (28.4, 0.030)]

# gain schedule: (upper speed bound [rad/s], design band)
SCHEDULE = [(14.0, "50->65 %"), (22.0, "65->80 %"), (math.inf, "85->100 %")]

# setpoint profile [rad/s]: (start time [s], value)
PROFILE = [(0.0, 9.0), (0.5, 13.0), (2.0, 20.0), (3.5, 28.0), (5.0, 9.0)]


def interp(table, x):
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def omega_ss(duty):
    return 0.0 if duty < MAP[0][0] else interp(MAP, duty)


def setpoint(t):
    return [v for t0, v in PROFILE if t >= t0][-1]


def run(gains_for, t_end=6.5, sub=20):
    w, u, u1, e1, e2 = 9.0, 0.5, 0.5, 0.0, 0.0
    log = []
    for k in range(int(t_end / T)):
        t = k * T
        b = gains_for(setpoint(t), w)
        e = setpoint(t) - w
        u = min(max(u + b[0] * e + b[1] * e1 + b[2] * e2, 0.0), 1.0)
        e2, e1 = e1, e
        for _ in range(sub):                      # plant integration inside T
            w += (omega_ss(u1) - w) / interp(TAU, w) * T / sub
        u1 = u
        log.append((t, setpoint(t), w, u))
    return log


def report(name, log):
    print(f"\n{name}")
    print("  segment          overshoot  settle(5%)  ripple(last 0.5 s)")
    for (t0, sp), (t1, _) in zip(PROFILE, PROFILE[1:] + [(6.5, None)]):
        if t0 == 0.0:
            continue
        prev = setpoint(t0 - T)
        seg = [r for r in log if t0 <= r[0] < t1]
        step = sp - prev
        over = max((r[2] - sp) * math.copysign(1, step) for r in seg) / abs(step) * 100
        settle = next((r[0] - t0 for i, r in enumerate(seg)
                       if all(abs(q[2] - sp) <= 0.05 * abs(step) for q in seg[i:])), None)
        tail = [r[2] for r in seg if r[0] >= t1 - 0.5]
        s = f"{settle * 1000:.0f} ms" if settle is not None else "   -"
        print(f"  {prev:4.1f} -> {sp:4.1f}     {over:6.1f} %  {s:>9s}   "
              f"{max(tail) - min(tail):.2f} rad/s")


def main():
    tc = float(sys.argv[1]) / 1000 if len(sys.argv) > 1 else 0.050
    sets = {name: design(*PLANTS[name][:2], tc)[0] for _, name in SCHEDULE}

    def band(v):
        return next(sets[n] for bound, n in SCHEDULE if v < bound)

    fixed = sets["50->65 %"]
    slow = design(*PLANTS["50->65 %"][:2], 0.200)[0]
    report(f"fixed, design point, tc = {tc * 1000:.0f} ms", run(lambda sp, w: fixed))
    report("fixed, tc = 200 ms (stable on all bands)", run(lambda sp, w: slow))
    report(f"scheduled on measured speed, tc = {tc * 1000:.0f} ms",
           run(lambda sp, w: band(w)))
    report(f"scheduled on max(setpoint, measured speed), tc = {tc * 1000:.0f} ms",
           run(lambda sp, w: band(max(sp, w))))
    print("\nscheduled gain sets [duty per rad/s]:")
    for bound, n in SCHEDULE:
        b = sets[n]
        print(f"  omega < {bound:>4}: {n:10s} b0 = {b[0]:.5f}  b1 = {b[1]:.5f}  b2 = {b[2]:.5f}")


if __name__ == "__main__":
    main()
