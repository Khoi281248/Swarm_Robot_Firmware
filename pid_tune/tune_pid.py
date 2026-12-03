#!/usr/bin/env python3
"""Pole placement for the digital motor speed PID, as modelled in the report.

Loop (one motor):  e -> PID(z) -> z^-1 -> ZOH -> K_h -> K1 / (tau s + 1) -> omega

    PID(z) = Kp + Ki T/2 (z+1)/(z-1) + Kd/T (z-1)/z = (b0 z^2 + b1 z + b2) / (z (z-1))
    G(z)   = K (1-a) / (z-a),   K = K_h K1,  a = exp(-T/tau)

    char. polynomial:  z^2 (z-1)(z-a) + K (1-a)(b0 z^2 + b1 z + b2)
                     = z^4 - (1+a) z^3 + (a + Kc b0) z^2 + Kc b1 z + Kc b2,   Kc = K (1-a)

The z^3 coefficient is fixed by the plant, so the four poles must sum to 1 + a.
Placed poles: a double pole p (closed-loop time constant tc) and a double pole q
that takes up the rest of the sum.

Design plant: running step 50 -> 65 % duty (fit_running.py).  The gains are then
checked on every measured operating band, with the duty clamped to [0, 1].

Units: e in wheel rad/s, u in duty (0..1).  ./tune_pid.py [tc_ms]
"""
import cmath
import math
import sys

T = 0.010                 # controlTask period [s]
K_H = 6.0                 # duty -> volt (DRV8833 on the 6 V rail)
TO_RAD = 2 * math.pi / 1400

# Measured small-signal plants (fit_running.py, 2026-12-03), mean of both motors:
# name: (K1 [rad/s/V], tau [s], base duty)
PLANTS = {
    "40->55 %":  (5.35, 0.301, 0.40),
    "50->65 %":  (4.34, 0.214, 0.50),   # design point
    "65->50 %":  (4.21, 0.338, 0.65),   # down-step (coasting)
    "65->80 %":  (8.60, 0.087, 0.65),
    "85->100 %": (9.29, 0.030, 0.85),
}
DESIGN = "50->65 %"


def poly_mul(p, q):
    r = [0.0] * (len(p) + len(q) - 1)
    for i, x in enumerate(p):
        for j, y in enumerate(q):
            r[i + j] += x * y
    return r


def roots(c):
    """Durand-Kerner, c = monic coefficients, highest power first."""
    n = len(c) - 1
    z = [(0.4 + 0.9j) ** k for k in range(n)]
    for _ in range(500):
        z = [zi - sum(ck * zi ** (n - k) for k, ck in enumerate(c)) /
             math.prod(zi - zj for j, zj in enumerate(z) if j != i)
             for i, zi in enumerate(z)]
    return z


def design(k1, tau, tc):
    a = math.exp(-T / tau)
    kc = K_H * k1 * (1 - a)
    p = math.exp(-T / tc)
    q = (1 + a - 2 * p) / 2
    want = poly_mul(poly_mul([1, -p], [1, -p]), poly_mul([1, -q], [1, -q]))
    b0 = (want[2] - a) / kc
    b1 = want[3] / kc
    b2 = want[4] / kc
    kd = b2 * T
    ki = (b0 + b1 + b2) / T
    kp = b0 - ki * T / 2 - kd / T
    return (b0, b1, b2), (kp, ki, kd), (p, q)


def closed_loop_poles(b, k1, tau):
    a = math.exp(-T / tau)
    kc = K_H * k1 * (1 - a)
    return roots([1, -(1 + a), a + kc * b[0], kc * b[1], kc * b[2]])


def simulate(b, k1, tau, base, step, t_end=1.5):
    """Incremental step of the speed setpoint around the operating point.
    Duty is clamped to [0, 1] (u is the change from the base duty)."""
    a = math.exp(-T / tau)
    y = 0.0
    u = u1 = 0.0          # u1: output delayed by one period
    e1 = e2 = 0.0
    ys, us = [], []
    for _ in range(int(t_end / T)):
        e = step - y
        u = u + b[0] * e + b[1] * e1 + b[2] * e2
        u = min(max(u, -base), 1 - base)
        e2, e1 = e1, e
        y = a * y + K_H * k1 * (1 - a) * u1
        u1 = u
        ys.append(y)
        us.append(u + base)
    over = (max(ys) - step) / step * 100
    settle = next((i * T for i in range(len(ys))
                   if all(abs(v - step) <= 0.05 * step for v in ys[i:])), None)
    return over, settle, max(us), min(us)


def main():
    tc = float(sys.argv[1]) / 1000 if len(sys.argv) > 1 else 0.050
    k1, tau, _ = PLANTS[DESIGN]
    b, (kp, ki, kd), (p, q) = design(k1, tau, tc)

    print(f"design plant {DESIGN}: K1 = {k1} rad/s/V, tau = {tau * 1000:.0f} ms, "
          f"T = {T * 1000:.0f} ms, target tc = {tc * 1000:.0f} ms")
    print(f"placed poles: p = {p:.4f} (x2), q = {q:.4f} (x2)")
    print(f"b0 = {b[0]:.5f}  b1 = {b[1]:.5f}  b2 = {b[2]:.5f}   [duty per rad/s]")
    print(f"Kp = {kp:.5f}  Ki = {ki:.4f} 1/s  Kd = {kd:.6f} s   [duty per rad/s]")
    print(f"per count/s (firmware): Kp = {kp * TO_RAD:.4e}  Ki = {ki * TO_RAD:.4e}  "
          f"Kd = {kd * TO_RAD:.4e}")

    print("\nsame gains on every band (setpoint step +2 rad/s, duty clamped):")
    print("band        max|z|   overshoot  settle(5%)  duty range")
    for name, (k, tu, base) in PLANTS.items():
        r = max(abs(z) for z in closed_loop_poles(b, k, tu))
        over, settle, umax, umin = simulate(b, k, tu, base, 2.0)
        s = f"{settle * 1000:.0f} ms" if settle is not None else "  -"
        print(f"{name:10s}  {r:6.3f}   {over:7.1f} %  {s:>9s}   {umin:.2f}..{umax:.2f}"
              f"{'   UNSTABLE' if r >= 1 else ''}")


if __name__ == "__main__":
    main()
