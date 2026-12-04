#!/usr/bin/env python3
"""Plot a closed-loop run against its setpoint and the report's model.

Top: wheel speed of both motors (10 ms encoder difference, light, and its
50 ms average), the setpoint profile, and the linear model of the report
(G(s) = 7 / (0.05 s + 1), 6 V, PID at 1 ms, same speed window as CL=3).
Bottom: duty applied, mean over each 10 ms log row.

    ./plot_closed_loop.py results/closed_loop/report_gains.csv [-o out.png]
"""
import argparse
import math

import matplotlib.pyplot as plt
import numpy as np

TO_RAD = 2 * math.pi / 1400
PROFILE = [(0, 9.0), (500, 13.0), (1500, 20.0), (2500, 28.0), (3500, 9.0)]
KP, KI, T, WIN = 0.1724, 9.032, 0.001, 5      # report gains, CL=3 window [steps]
K_PLANT, TAU = 6 * 7, 0.05                     # K_h K_1, tau_1 of the report

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"


def setpoint(t_ms):
    return [v for t0, v in PROFILE if t_ms >= t0][-1]


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    t = d["time_ms"]
    dt = np.diff(t) / 1000
    w1 = np.diff(d["enc1_counts"]) * TO_RAD / dt
    w2 = np.diff(d["enc2_counts"]) * TO_RAD / dt
    return t[1:], w1, w2, d["duty1"][:-1], d["duty2"][:-1]


def simulate(t_end_ms, w0=9.0):
    """Linear model of the report, started in steady state at w0."""
    a = math.exp(-T / TAU)
    b0, b1 = KP + T * KI / 2, -KP + T * KI / 2
    w = w0
    u = u_applied = w0 / K_PLANT
    hist = [w0] * WIN
    e1 = 0.0
    t, ws, us = [], [], []
    for k in range(int(t_end_ms)):
        w = a * w + (1 - a) * K_PLANT * u_applied
        hist = hist[1:] + [w]
        u_applied = u
        e = setpoint(k) - sum(hist) / WIN
        u = min(1.0, max(0.0, u + b0 * e + b1 * e1))
        e1 = e
        t.append(k + 1)
        ws.append(w)
        us.append(u_applied)
    return np.array(t), np.array(ws), np.array(us)


def smooth(x, n=5):
    return np.convolve(x, np.ones(n) / n, mode="full")[:len(x)] * n / np.minimum(
        np.arange(1, len(x) + 1), n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()

    t, w1, w2, d1, d2 = load(args.csv)
    ts, ws, us = simulate(t[-1])
    sp_t = np.arange(0, t[-1] + 1)
    sp = [setpoint(x) for x in sp_t]

    plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK,
                         "xtick.color": INK2, "ytick.color": INK2, "text.color": INK})
    fig, (ax, axd) = plt.subplots(2, 1, figsize=(7.5, 5.2), sharex=True,
                                  gridspec_kw={"height_ratios": [2.2, 1]})

    ax.plot(sp_t / 1000, sp, color=INK2, lw=1.2, ls="--", label="Setpoint")
    ax.plot(ts / 1000, ws, color=AQUA, lw=2, label="Model (report)")
    for w, c, name in ((w1, BLUE, "Motor 1"), (w2, ORANGE, "Motor 2")):
        ax.plot(t / 1000, w, color=c, lw=0.8, alpha=0.25)
        ax.plot(t / 1000, smooth(w), color=c, lw=2, label=f"{name} (50 ms mean)")
    ax.set_ylabel("Wheel speed [rad/s]")
    ax.set_ylim(0, 40)

    axd.plot(ts / 1000, us, color=AQUA, lw=2)
    axd.plot(t / 1000, d1, color=BLUE, lw=1.5)
    axd.plot(t / 1000, d2, color=ORANGE, lw=1.5)
    axd.set_ylabel("Duty")
    axd.set_ylim(0, 1.05)
    axd.set_xlabel("Time [s]")
    axd.set_xlim(0, t[-1] / 1000)

    for a in (ax, axd):
        a.grid(True, color=GRID, lw=0.8)
        a.set_axisbelow(True)
        for s in ("top", "right"):
            a.spines[s].set_visible(False)
    ax.legend(loc="upper left", frameon=False, ncol=2)
    ax.set_title(f"Speed PID on the robot: Kp = {KP}, Ki = {KI}, Kd = 0, T = 1 ms",
                 loc="left", fontsize=10)
    fig.tight_layout()

    out = args.out or args.csv.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=160)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
