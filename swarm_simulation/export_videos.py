"""Render the formation and moving-in-line demos to MP4 (real time).

Usage (from this folder):  .venv/bin/python export_videos.py [formation|line]
(no argument: both)
Output: videos/formation_{circle,square,hexagon}.mp4
        videos/line_{square,circle,hexagon}_a{45,60,30}.mp4
        (videos/ is git-ignored; the number is the switch angle ALPHA in deg)
Needs ffmpeg on the PATH.
"""
import contextlib
import io
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import numpy as np

import formation
import line_moving

OUT = Path(__file__).resolve().parent / "videos"
T_FORMATION = 10.0      # formation videos length [s]
T_TAIL = 5.0            # line videos: one lap after T_WAIT, plus this [s]
ALPHAS = (45, 60, 30)   # switch angles of the moving-in-line videos [deg]


def export(module, shape, duration, name, suffix="", **kwargs):
    sim, fig, ax = module.make_demo(shape, **kwargs)
    path = OUT / f"{name}_{shape}{suffix}.mp4"
    with contextlib.redirect_stdout(io.StringIO()):     # per-step status line
        sim.sim(fig, ax, save=str(path), duration=duration)
    print(f"{path.relative_to(OUT.parent)}  ({duration:.0f} s)")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    which = sys.argv[1:] or ["formation", "line"]
    if "formation" in which:
        for shape in formation.SHAPES:
            export(formation, shape, T_FORMATION, "formation")
    for deg in ALPHAS if "line" in which else ():
        for shape, (_, lap) in line_moving.PATHS.items():
            t = line_moving.T_WAIT + lap / line_moving.V_LEADER + T_TAIL
            export(line_moving, shape, t, "line", f"_a{deg}", alpha=np.radians(deg))
