import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation
from potential_field import potential_field

GROUND_SIZE = 1.0
unit_v = 0.2
leader = 0          # the robot id
eps = 1e-9

centre = cx = cy = 0.5
R = 0.35

#def move(t: float):
#    _r = 0.1
#    _v = 0.05
#    omega = _v / _r
#
#    return np.array([_r * np.sin(omega*t) * omega,
#                     _r * np.cos(omega*t) * omega,
#                     omega])

def move(pos: np.ndarray):
    th = pos[:, -1]

    _r = 0.05
    omega = np.ones(th.shape) / _r

    ct, st = np.cos(th+omega), np.sin(th+omega)

    return unit_v * np.array([st, -ct, omega]).T

import sys
class Formation(SwarmSimulation):
    "using leader = 0 here to simplify simulation logic"
    def update(self):
        self.t_ref += self.dt
        sys.stdout.write(f"\r\033[2KTime: {self.t_ref:.2f} s")

        if self.t_ref < 5.0:
            p_d = potential_field(self.robots, self.conf)
            self.robots[:, :-1] += p_d * self.dt
            the = np.atan2(p_d[:, 1], p_d[:,0])
            self.robots[:, -1] = np.where(np.linalg.norm(p_d, axis=1) < eps, self.conf[:,-1], the)
        else:
            ref = self.move(self.robots)
            self.robots += ref * self.dt

    def connect_robot(self):
        """Round-like topology"""
        self.neighboor = [None, 0, 1, 2, 3, 4, 5, 6, 7, 8]
    
    def get_moving_function(self, func):
        self.move = func

    def get_targ_config(self, conf: np.ndarray):
        self.conf = conf

if __name__ == "__main__":
    # --- Visualization Setup ---
    robot_num = 10
    th = np.arange(0, 2*np.pi, 2*np.pi/robot_num)
    x = cx + R * np.cos(th)
    y = cy + R * np.sin(th)
    dx = x - cx
    dy = y - cy
    theta = np.arctan2(dy, dx) + np.pi / 2

    end = np.array([x, y, theta])

    sim = Formation(n_bots=robot_num, ground_size=GROUND_SIZE)
    sim.get_targ_config(end.T)
    sim.connect_robot()
    sim.get_moving_function(move)

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    
    th = np.linspace(0, 2*np.pi, 200)
    x = cx + R * np.cos(th)
    y = cy + R * np.sin(th)
    ax.plot(x, y, 'r--', label='Reference')
    ax.set_aspect('equal')
    ax.legend()

    ax.plot()
    sim.sim(fig, ax)
