import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation
from potential_field import potential_field

GROUND_SIZE = 1.0
unit_v = 0.2
leader = 0          # the robot id

centre = cx = cy = 0.5
R = 0.35

def move(t: float):
    _r = 0.05
    _v = 0.025
    omega = 0.05 / _r

    return np.array([- _r * np.sin(omega*t) * omega,
                     _r * np.cos(omega*t) * omega,
                     omega])

import sys
class Formation(SwarmSimulation):
    "using leader = 0 here to simplify simulation logic"
    def update(self):
        self.t_ref += self.dt
        sys.stdout.write(f"\r\033[2KTime: {self.t_ref:.2f} s")

        if self.t_ref < 4.0:
            p_d = potential_field(self.robots, self.conf)
            self.robots[:, :-1] += p_d * self.dt
            self.robots[:, -1] = np.atan2(p_d[:, 1], p_d[:,0])
        else:
            ref = self.move(self.t_ref)
            self.robots += ref * self.dt

        #for i in range(self.n_bots):
        #    if i == leader:
        #        self.conf[i] = ref
        #        continue
            # update endpoint according to the neighbor
            #_th = self.robots[self.neighboor[i], -1]
            #cth, sth = np.cos(_th), np.sin(_th)
            #T = np.array([[cth, sth, 0], [-sth, cth, 0], [0 , 0, 1]])
            #self.conf[i] = self.robots[i] + T @ diff
    
        #p_d = potential_field(self.robots, self.conf)[1:]
        #self.robots[0] = ref
        #self.robots[1:, :-1] += p_d * self.dt
        #self.robots[1:, -1] = np.atan2(p_d[:, 1], p_d[:, 0])
    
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
    end = np.array([x, y, th])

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
