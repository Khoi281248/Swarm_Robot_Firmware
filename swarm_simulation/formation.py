import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation, D_SAFE, V_MAX
from potential_field import potential_field

eps = 1e-9

class Formation(SwarmSimulation):
    
    def update(self):
        self.t_ref += self.dt
        p_d = potential_field(self.robots, self.conf)
        # limit the speed to V_MAX, keeping the direction
        speed = np.linalg.norm(p_d, axis=1, keepdims=True)
        p_d *= np.minimum(1.0, V_MAX / np.maximum(speed, eps))
        self.robots[:, :-1] += p_d * self.dt
        the = np.atan2(p_d[:, 1], p_d[:,0])
        self.robots[:, -1] = np.where(np.linalg.norm(p_d, axis=1) < eps, self.conf[:,-1], the)
        d = self.min_distance()
        if d < D_SAFE:
            print(f"t = {self.t_ref:.2f} s: robots too close, d = {d:.4f} m")

    def get_targ_config(self, conf: np.ndarray):
        self.conf = conf

# Target shapes: n robots evenly spaced (by arc length) along the outline,
# centred at (cx, cy). r is the circumradius, so all shapes fit in the same
# circle. Each returns the target configurations (n, 3) = (x, y, theta = 0).
def circle_conf(n: int, cx=0.5, cy=0.5, r=0.35) -> np.ndarray:
    th = np.arange(n) * 2 * np.pi / n
    return np.array([cx + r * np.cos(th), cy + r * np.sin(th), 0 * th]).T


def polygon_conf(n: int, corners: np.ndarray) -> np.ndarray:
    """n points evenly spaced along the closed polygon `corners`,
    the first one on corners[0]."""
    seg = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(seg, axis=1)
    s = np.arange(n) * lengths.sum() / n                    # arc lengths
    k = np.searchsorted(np.cumsum(lengths), s, side='right')
    a = (s - np.concatenate(([0], np.cumsum(lengths)))[k]) / lengths[k]
    xy = corners[k] + a[:, None] * seg[k]
    return np.column_stack([xy, np.zeros(n)])


def regular_polygon_conf(n: int, sides: int, start_deg: float,
                         cx=0.5, cy=0.5, r=0.35) -> np.ndarray:
    a = np.radians(start_deg + 360 / sides * np.arange(sides))
    corners = np.array([cx + r * np.cos(a), cy + r * np.sin(a)]).T
    return polygon_conf(n, corners)


def square_conf(n: int, cx=0.5, cy=0.5, r=0.35) -> np.ndarray:
    """Axis-aligned square, side r*sqrt(2), starting from the bottom-left corner."""
    return regular_polygon_conf(n, 4, 225, cx, cy, r)


def hexagon_conf(n: int, cx=0.5, cy=0.5, r=0.35) -> np.ndarray:
    """Regular hexagon with a flat bottom, side r, starting from the
    bottom-left corner."""
    return regular_polygon_conf(n, 6, 240, cx, cy, r)


SHAPES = {"circle": circle_conf, "square": square_conf, "hexagon": hexagon_conf}


def make_demo(shape: str = "circle", robot_num: int = 10, ground_size: float = 1.0):
    """Simulation and figure of the formation demo for one shape."""
    end = SHAPES[shape](robot_num)
    outline = SHAPES[shape](360)
    sim = Formation(n_bots=robot_num, ground_size=ground_size)
    sim.get_targ_config(end)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, ground_size)
    ax.set_ylim(0, ground_size)
    ax.set_aspect('equal')
    ax.set_title(f"Swarm Simulation: formation ({shape})")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    ax.plot(*np.vstack([outline, outline[:1]])[:, :2].T, 'r--', lw=1)
    ax.scatter(end[:, 0], end[:, 1], color="red", label="Endpoint")
    return sim, fig, ax


if __name__ == "__main__":
    import sys
    shape = sys.argv[1] if len(sys.argv) > 1 else "circle"
    if shape not in SHAPES:
        sys.exit(f"unknown shape {shape!r}, choose from {list(SHAPES)}")
    sim, fig, ax = make_demo(shape)
    sim.sim(fig, ax)
