"""Render the formation and moving-in-line demos to MP4 (real time).

Usage (from this folder):  .venv/bin/python export_videos.py
Output: videos/formation_{circle,square,hexagon}.mp4
        videos/line_{square,circle,hexagon}.mp4      (videos/ is git-ignored)
Needs ffmpeg on the PATH.
"""
import contextlib
import io
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import formation
import line_moving

OUT = Path(__file__).resolve().parent / "videos"
T_FORMATION = 10.0      # formation videos length [s]
T_TAIL = 5.0            # line videos: one lap after T_WAIT, plus this [s]


def export(module, shape, duration, name):
    sim, fig, ax = module.make_demo(shape)
    path = OUT / f"{name}_{shape}.mp4"
    with contextlib.redirect_stdout(io.StringIO()):     # per-step status line
        sim.sim(fig, ax, save=str(path), duration=duration)
    print(f"{path.relative_to(OUT.parent)}  ({duration:.0f} s)")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for shape in formation.SHAPES:
        export(formation, shape, T_FORMATION, "formation")
    for shape, (_, lap) in line_moving.PATHS.items():
        t = line_moving.T_WAIT + lap / line_moving.V_LEADER + T_TAIL
        export(line_moving, shape, t, "line")
