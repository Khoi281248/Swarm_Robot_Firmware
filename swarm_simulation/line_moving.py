"""Moving in line ("snake"): only the leader knows the target, every other
robot follows the robot ahead of it (its prior).

Robot i (i >= 1) has prior i-1. With p = q = [SPACING, 0]:

  * normal case, |theta_{i-1} - theta_i| <= ALPHA:
        d     = x_{i-1} - x_i                    (distance vector, heading ignored)
        phi   = atan2(d)
        p^c   = R(phi) p
        goal  = x_i + (d - p^c) = x_{i-1} - p^c
    i.e. robot i aims at the point SPACING behind its prior on the line that
    joins them.

  * heading case, |theta_{i-1} - theta_i| > ALPHA:
        q^c   = R(theta_{i-1}) q                 (q in the prior's local frame)
        goal  = x_{i-1} - q^c
    i.e. robot i aims at the point SPACING directly behind its prior.

The leader (robot 0) tracks leader_goal(t): a square, circle or hexagon path
(choose with `python line_moving.py [square|circle|hexagon] [ALPHA in deg]`).
ALPHA (default 45 deg) is the heading difference above which a robot stops
following along the line to its prior and goes directly behind it. All robots
reach their goals with the potential field of potential_field.py
(attraction to the goal + repulsion from the others), speed limited to V_MAX.
"""
import sys

import numpy as np
import matplotlib.pyplot as plt

from setup import SwarmSimulation, D_SAFE, V_MAX
from potential_field import potential_field

GROUND_SIZE = 1.0
SPACING = 0.15          # distance between a robot and its prior [m]
ALPHA = np.radians(45)  # heading difference that switches to the heading case
eps = 1e-9

# Paths of the leader
SQ_CENTRE = np.array([0.5, 0.5])    # centre of every path
SQ_SIDE = 0.95           # [m]
CIRCLE_R = SQ_SIDE / 2   # circle radius [m]
HEX_R = SQ_SIDE / 2      # hexagon circumradius (= side length) [m]
V_LEADER = 0.1          # speed of the leader's goal along the path [m/s]
T_WAIT = 3.0            # goal holds at the start point while the line forms [s]


def wrap(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def arc_length(t: float) -> float:
    """Distance travelled by the leader's goal at time t."""
    return max(t - T_WAIT, 0.0) * V_LEADER


def polygon_goal(t: float, corners: np.ndarray) -> np.ndarray:
    """Goal (x, y) moving along the closed polygon `corners` at V_LEADER,
    starting from corners[0]."""
    seg = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(seg, axis=1)
    s = arc_length(t) % lengths.sum()
    k = np.searchsorted(np.cumsum(lengths), s, side='right')
    a = (s - lengths[:k].sum()) / lengths[k]
    return corners[k] + a * seg[k]


def square_goal(t: float) -> np.ndarray:
    """Leader's goal (x, y) at time t: moves counter-clockwise around the
    square at V_LEADER, starting from the bottom-left corner."""
    h = SQ_SIDE / 2
    corners = SQ_CENTRE + np.array([[-h, -h], [h, -h], [h, h], [-h, h]])
    return polygon_goal(t, corners)


def circle_goal(t: float) -> np.ndarray:
    """Leader's goal (x, y) at time t: moves counter-clockwise around the
    circle at V_LEADER, starting from the bottom point."""
    a = -np.pi / 2 + arc_length(t) / CIRCLE_R
    return SQ_CENTRE + CIRCLE_R * np.array([np.cos(a), np.sin(a)])


def hexagon_goal(t: float) -> np.ndarray:
    """Leader's goal (x, y) at time t: moves counter-clockwise around the
    regular hexagon at V_LEADER, starting from the bottom-left corner
    (flat bottom side)."""
    a = np.radians(240 + 60 * np.arange(6))
    corners = SQ_CENTRE + HEX_R * np.array([np.cos(a), np.sin(a)]).T
    return polygon_goal(t, corners)


# name: (goal function, length of one lap [m])
PATHS = {
    "square": (square_goal, 4 * SQ_SIDE),
    "circle": (circle_goal, 2 * np.pi * CIRCLE_R),
    "hexagon": (hexagon_goal, 6 * HEX_R),
}


def line_goal(prior: np.ndarray, robot: np.ndarray, spacing: float = SPACING,
              alpha: float = ALPHA):
    """Goal (x, y, theta) of a robot that follows `prior` in a line.

    prior, robot: configurations (x, y, theta).
    Returns (goal, behind) where behind is True when the heading case
    (|heading difference| > alpha) was used.
    """
    p = q = np.array([spacing, 0.0])
    behind = abs(wrap(prior[2] - robot[2])) > alpha
    if behind:
        q_c = rot(prior[2]) @ q                 # behind the prior, its frame
        xy = prior[:2] - q_c
    else:
        d = prior[:2] - robot[:2]               # distance vector
        p_c = rot(np.arctan2(d[1], d[0])) @ p
        xy = robot[:2] + (d - p_c)              # = prior - p_c
    return np.array([xy[0], xy[1], prior[2]]), behind


def line_goals(robots: np.ndarray, leader_xy: np.ndarray, spacing: float = SPACING,
               alpha: float = ALPHA):
    """Goals of the whole line: robot 0 gets leader_xy, robot i follows i-1."""
    goals = np.empty_like(robots)
    goals[0] = [leader_xy[0], leader_xy[1], robots[0, 2]]
    behind = np.zeros(len(robots), dtype=bool)
    for i in range(1, len(robots)):
        goals[i], behind[i] = line_goal(robots[i - 1], robots[i], spacing, alpha)
    return goals, behind


class LineMoving(SwarmSimulation):
    """Robot 0 is the leader, robot i follows robot i-1."""

    def __init__(self, *args, leader_goal=square_goal, alpha=ALPHA, **kwargs):
        super().__init__(*args, **kwargs)
        self.leader_goal = leader_goal
        self.alpha = alpha
        self.goals = self.robots.copy()
        self.behind = np.zeros(self.n_bots, dtype=bool)
        self.artists = None                     # (chain line, goal markers)

    def update(self):
        self.t_ref += self.dt
        self.goals, self.behind = line_goals(self.robots, self.leader_goal(self.t_ref),
                                             alpha=self.alpha)

        p_d = potential_field(self.robots, self.goals)
        speed = np.linalg.norm(p_d, axis=1, keepdims=True)
        p_d *= np.minimum(1.0, V_MAX / np.maximum(speed, eps))
        speed = speed[:, 0]
        self.robots[:, :2] += p_d * self.dt
        # heading follows the motion, held when (almost) stopped
        moving = speed > 1e-3
        self.robots[moving, 2] = np.arctan2(p_d[moving, 1], p_d[moving, 0])

        d = self.min_distance()
        sys.stdout.write(f"\r\033[2KTime: {self.t_ref:.2f} s   min dist: {d:.3f} m"
                         f"   behind-case: {np.flatnonzero(self.behind).tolist()}")
        if self.artists is not None:
            chain, goal_pts = self.artists
            chain.set_data(self.robots[:, 0], self.robots[:, 1])
            goal_pts.set_offsets(self.goals[:, :2])


def random_start(n: int, rng, lo: float = 0.08, hi: float = 0.92) -> np.ndarray:
    """n random configurations (x, y, theta) in [lo, hi]^2, positions pairwise
    at least D_SAFE apart, random headings."""
    P = []
    while len(P) < n:
        p = rng.uniform(lo, hi, 2)
        if all(np.linalg.norm(p - q) >= D_SAFE for q in P):
            P.append(p)
    return np.column_stack([P, rng.uniform(-np.pi, np.pi, n)])


def make_demo(shape: str = "square", robot_num: int = 10, ground_size: float = GROUND_SIZE,
              alpha: float = ALPHA, seed: int = 0):
    """Simulation and figure of the moving-in-line demo for one leader path,
    starting from a random configuration (seed)."""
    leader_goal, lap = PATHS[shape]
    sim = LineMoving(n_bots=robot_num, ground_size=ground_size, leader_goal=leader_goal,
                     alpha=alpha)
    sim.robots = random_start(robot_num, np.random.default_rng(seed))

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, ground_size)
    ax.set_ylim(0, ground_size)
    ax.set_aspect('equal')
    ax.set_title(f"Swarm Simulation: moving in line ({shape}, "
                 f"alpha = {np.degrees(alpha):.0f} deg)")
    ax.set_xlabel("x"); ax.set_ylabel("y")

    ref = np.array([leader_goal(T_WAIT + s / V_LEADER)
                    for s in np.linspace(0, lap, 361)])
    ax.plot(ref[:, 0], ref[:, 1], 'r--', label='Leader path')
    chain, = ax.plot([], [], '-', color='gray', lw=1, zorder=0)
    goal_pts = ax.scatter([], [], s=15, c='tab:blue', marker='x', label='Goals')
    sim.artists = (chain, goal_pts)
    return sim, fig, ax


if __name__ == "__main__":
    shape = sys.argv[1] if len(sys.argv) > 1 else "square"
    if shape not in PATHS:
        sys.exit(f"unknown shape {shape!r}, choose from {list(PATHS)}")
    alpha = np.radians(float(sys.argv[2])) if len(sys.argv) > 2 else ALPHA
    sim, fig, ax = make_demo(shape, alpha=alpha)
    sim.sim(fig, ax)
