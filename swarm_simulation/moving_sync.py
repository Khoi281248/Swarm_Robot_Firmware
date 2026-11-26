import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation
from potential_field import potential_field

GROUND_SIZE = 1.0
unit_v = 0.2
leader = 0          # the robot id

def move(pos: np.ndarray):
    th = pos[-1]

    R = 2.0
    omega = - unit_v / R

    ct, st = np.cos(th), np.sin(th)

    return unit_v * np.array([st, -ct, omega / unit_v])

class Formation(SwarmSimulation):
    "using leader = 0 here to simplify simulation logic"
    def update(self):
        self.t_ref += self.dt
        diff = self.move(self.robots[leader]) * self.dt

        for i in range(self.n_bots):
            if i == leader:
                self.conf[i, :] = self.robots[i] + diff
                continue
            # update endpoint according to the neighboor
            _th = self.robots[self.neighboor[i], -1]
            cth, sth = np.cos(_th), np.sin(_th)
            T = np.array([[cth, sth, 0], [-sth, cth, 0], [0 , 0, 1]])
            self.conf[i, :] = self.robots[i] + T @ diff


        p_d = potential_field(self.robots, self.conf)
        self.robots[:, :-1] += p_d * self.dt
        self.robots[:, -1] = np.atan2(p_d[:, 1], p_d[:,0])
    
    def connect_robot(self):
        """Round-like topology"""
        self.neighboor = [None, 0, 1, 2, 3, 4, 5, 6, 7, 8]
        self.conf = self.robots
    
    def get_moving_function(self, func):
        self.move = func

if __name__ == "__main__":
    # --- Visualization Setup ---
    robot_num = 10
    
    sim = Formation(n_bots=robot_num, ground_size=GROUND_SIZE)
    sim.connect_robot()
    sim.get_moving_function(move)

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    sim.sim(fig, ax)
