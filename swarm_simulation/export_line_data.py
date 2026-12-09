"""Run the moving-in-line (snake) demo headless and export the report data.

Usage (from this folder):  .venv/bin/python export_line_data.py
Output: ../../report/latex_port/data/line_*.csv, metrics are printed.

One demonstration run per path: N robots from a random start (seed 0), the
algorithm taken unchanged from line_moving.py with switch angle ALPHA_DEG.
"""
import contextlib
import io
from pathlib import Path

import numpy as np

with contextlib.redirect_stdout(io.StringIO()):         # numpy version banner
    import line_moving as lm

OUT = Path(__file__).resolve().parents[2] / "report" / "latex_port" / "data"
N = 10
SEED = 0
ALPHA_DEG = 60          # switch angle used in the report [deg]
EPS = 0.005             # spacing / leader tolerance [m]
SNAP_T = {"square": (0.0, 3.0, 20.0, 53.0),    # snapshot instants [s]
          "circle": (0.0, 3.0, 20.0, 55.0)}


def run(shape, laps=2):
    """Simulate `laps` laps of the leader path after T_WAIT."""
    sim, fig, ax = lm.make_demo(shape, robot_num=N, seed=SEED,
                               alpha=np.radians(ALPHA_DEG))
    lm.plt.close(fig)
    goal_f, lap = lm.PATHS[shape]
    steps = int(round((lm.T_WAIT + laps * lap / lm.V_LEADER) / sim.dt))
    H, G = [sim.robots.copy()], [goal_f(0.0)]
    with contextlib.redirect_stdout(io.StringIO()):     # per-step status line
        for _ in range(steps):
            sim.update()
            H.append(sim.robots.copy())
            G.append(goal_f(sim.t_ref))
    H, G = np.array(H), np.array(G)
    t = np.arange(len(H)) * sim.dt
    P = H[:, :, :2]
    D = np.linalg.norm(P[:, :, None] - P[:, None], axis=3) + np.eye(N) * 1e3
    gerr = np.abs(np.linalg.norm(np.diff(P, axis=1), axis=2) - lm.SPACING).max(axis=1)
    lerr = np.linalg.norm(P[:, 0] - G, axis=1)
    speed = np.r_[0, np.linalg.norm(np.diff(P, axis=0), axis=2).max(axis=1) / sim.dt]
    formed = np.nonzero((gerr <= EPS) & (lerr <= EPS))[0]
    return dict(t=t, H=H, gerr=gerr, lerr=lerr, dmin=D.min(axis=(1, 2)), speed=speed,
                t_first=t[formed[0]] if len(formed) else np.inf,
                last_lap=t >= lm.T_WAIT + (laps - 1) * lap / lm.V_LEADER)


def save(name, header, columns, step=1):
    data = np.column_stack(columns)[::step]
    np.savetxt(OUT / name, data, delimiter=",", header=",".join(header),
               comments="", fmt="%.6g")


def main():
    OUT.mkdir(exist_ok=True)
    print(f"N = {N}, seed {SEED}, alpha = {ALPHA_DEG} deg; "
          "steady values from lap 2")
    for shape in SNAP_T:
        r = run(shape)
        m = r["last_lap"]
        print(f"{shape:7s} first formed {r['t_first']:.2f} s, "
              f"gap err lap 2: mean {r['gerr'][m].mean()*1e3:.1f} mm, "
              f"max {r['gerr'][m].max()*1e3:.1f} mm, "
              f"leader err max {r['lerr'][m].max()*1e3:.1f} mm, "
              f"d_min {r['dmin'].min():.4f} m, v_max {r['speed'].max():.3f} m/s")
        # chain at a few instants: one row per robot, columns x<k>, y<k>
        header, cols = [], []
        for k, ts in enumerate(SNAP_T[shape]):
            j = int(round(ts / (r["t"][1] - r["t"][0])))
            header += [f"x{k}", f"y{k}"]
            cols += [r["H"][j, :, 0], r["H"][j, :, 1]]
        save(f"line_snap_{shape}.csv", header, cols)
        save(f"line_metrics_{shape}.csv", ["t", "gerr", "lerr", "dmin", "v"],
             [r["t"], r["gerr"], r["lerr"], r["dmin"], r["speed"]], step=5)


if __name__ == "__main__":
    main()
