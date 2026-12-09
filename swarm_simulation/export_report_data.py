"""Run the swarm simulations headless and export the data used in the report.

Usage (from this folder):  .venv/bin/python export_report_data.py
Output: ../../report/latex_port/data/swarm_*.csv, metrics are printed.

The algorithm is imported from setup.py, potential_field.py, formation.py and
moving_sync.py. The "old" scenario reproduces the first version (single row,
smaller repulsion, no speed limit) for comparison.
"""
import contextlib
import io
from pathlib import Path

import numpy as np

import formation
import moving_sync
import potential_field as pf
from setup import D_SAFE, V_MAX

OUT = Path(__file__).resolve().parents[2] / "report" / "latex_port" / "data"
N, CENTRE, R = 10, 0.5, 0.35
EPS_P = 0.005                   # goal tolerance [m]
NEW = (pf.rho_0, pf.k_r)        # values in potential_field.py
OLD = (0.10, 1e-4)


def old_start():
    return np.array([[(i + 1)/(N + 1), 1/N, np.pi/2] for i in range(N)])


def circle_goal():
    th = np.arange(N) * 2 * np.pi / N
    return np.array([CENTRE + R*np.cos(th), CENTRE + R*np.sin(th), 0*th]).T


def run(goal, start=None, params=NEW, v_max=V_MAX, t_end=8.0):
    pf.rho_0, pf.k_r = params
    formation.V_MAX = v_max
    sim = formation.Formation(n_bots=len(goal))
    sim.get_targ_config(goal)
    if start is not None:
        sim.robots = start.copy()
    H, V = [sim.robots.copy()], []
    with contextlib.redirect_stdout(io.StringIO()):     # distance warnings
        for _ in range(int(round(t_end / sim.dt))):
            sim.update()
            H.append(sim.robots.copy())
            V.append((H[-1][:, :2] - H[-2][:, :2]) / sim.dt)
    V.append(V[-1])
    pf.rho_0, pf.k_r = NEW
    formation.V_MAX = V_MAX
    H, V = np.array(H), np.array(V)
    t = np.arange(len(H)) * sim.dt
    P = H[:, :, :2]
    D = np.linalg.norm(P[:, :, None] - P[:, None], axis=3)
    D += np.eye(len(goal)) * 1e3
    err = np.linalg.norm(P - goal[:, :2], axis=2).max(axis=1)
    dth = np.abs(np.angle(np.exp(1j*np.diff(H[:, :, 2], axis=0)))) / sim.dt
    outside = np.nonzero(err > EPS_P)[0]
    if len(outside) == 0:
        t_conv = 0.0
    elif outside[-1] == len(t) - 1:
        t_conv = None                           # never converged
    else:
        t_conv = t[outside[-1] + 1]
    return dict(t=t, H=H, dmin=D.min(axis=(1, 2)), err=err,
                speed=np.linalg.norm(V, axis=2).max(axis=1),
                wmax=dth.max(), t_conv=t_conv)


def report(name, r):
    print(f"{name:28s} t_conv={r['t_conv']}  final_err={r['err'][-1]:.2e} m  "
          f"d_min={r['dmin'].min():.4f} m  v_max={r['speed'].max():.3f} m/s  "
          f"w_max={r['wmax']:.0f} rad/s")


def save(name, header, columns, step=2):
    data = np.column_stack(columns)[::step]
    np.savetxt(OUT / name, data, delimiter=",", header=",".join(header),
               comments="", fmt="%.6g")


def traj_columns(H):
    header, cols = [], []
    for i in range(H.shape[1]):
        header += [f"x{i}", f"y{i}"]
        cols += [H[:, i, 0], H[:, i, 1]]
    return header, cols


def total_potential(P, goal):
    e = np.linalg.norm(P - goal, axis=1)
    ua = np.where(e <= pf.d_0, pf.k_a*e**2,
                  2*pf.k_a*pf.d_0*e - pf.k_a*pf.d_0**2).sum()
    d = np.linalg.norm(P[:, None] - P[None], axis=2)[np.triu_indices(len(P), 1)]
    d = d[d <= pf.rho_0]
    return ua + (0.5*pf.k_r*(1/d - 1/pf.rho_0)**2).sum()


def main():
    OUT.mkdir(exist_ok=True)
    goal = circle_goal()
    new = run(goal, t_end=12.0)
    old = run(goal, start=old_start(), params=OLD, v_max=np.inf, t_end=12.0)
    report("formation (old version)", old)
    report("formation (current code)", new)
    print(f"D_SAFE={D_SAFE:.4f} m")

    header, cols = traj_columns(new["H"])
    save("swarm_traj.csv", header, cols)
    save("swarm_metrics.csv",
         ["t", "dmin", "err", "v", "dmint", "errt", "vt"],
         [old["t"]] + [r[k] for r in (old, new)
                       for k in ("dmin", "err", "speed")])

    U0 = total_potential(new["H"][0, :, :2], goal[:, :2])
    bound = pf.rho_0 / (1 + pf.rho_0*np.sqrt(2*U0/pf.k_r))
    print(f"U(0)={U0:.3f}  guaranteed distance bound={bound*1000:.2f} mm")

    print("\n-- random initial offsets of +-5 mm")
    trials = []
    for seed in range(100):
        s0 = new["H"][0].copy()
        s0[:, :2] += np.random.default_rng(seed).uniform(-0.005, 0.005, (N, 2))
        trials.append(run(goal, start=s0, t_end=20))
    print("d_min", min(r["dmin"].min() for r in trials),
          "t_conv max", max(r["t_conv"] for r in trials))

    print("\n-- k_r sweep")
    for kr in (1e-4, 3e-4, 1e-3, 2e-3, 3e-3, 1e-2):
        report(f"k_r={kr:g}", run(goal, params=(NEW[0], kr), t_end=15))

    print("\n-- head-on swap of two robots")
    g = np.array([[0.8, 0.5, 0.0], [0.2, 0.5, 0.0]])
    s = g[::-1].copy()
    stuck = run(g, start=s)
    s2 = s.copy()
    s2[0, 1] += 0.001
    free = run(g, start=s2)
    report("collinear", stuck)
    report("1 mm offset", free)
    print("stuck positions:", stuck["H"][-1, :, :2].round(4).tolist())
    save("swarm_swap.csv", ["t", "d", "e", "do", "eo"],
         [stuck["t"], stuck["dmin"], stuck["err"], free["dmin"], free["err"]])

    print("\n-- synchronised motion (moving_sync.py)")
    t_form = moving_sync.T_FORM
    sim = moving_sync.Formation(n_bots=N)
    sim.get_targ_config(goal)
    sim.get_moving_function(moving_sync.move)
    H, T = [sim.robots.copy()], [0.0]
    with contextlib.redirect_stdout(io.StringIO()):
        while sim.t_ref < t_form + 2.0:
            sim.update()
            H.append(sim.robots.copy())
            T.append(sim.t_ref)
    H = np.array(H)
    k0 = int(np.argmax(np.array(T) >= t_form))
    P = H[:, :, :2]
    D = np.linalg.norm(P[:, :, None] - P[:, None], axis=3)
    print(f"d_min over whole run: {(D + np.eye(N)*1e3).min():.4f} m")
    print(f"shape distortion while moving: {np.abs(D[k0:] - D[k0]).max():.2e} m")
    v = moving_sync.move(H[k0])
    off = np.angle(np.exp(1j*(np.arctan2(v[:, 1], v[:, 0]) - H[k0][:, 2])))
    print(f"velocity direction minus heading: {np.degrees(off[0]):.1f} deg")
    header, cols = traj_columns(H[k0:])
    save("swarm_sync.csv", header, cols)


if __name__ == "__main__":
    main()
