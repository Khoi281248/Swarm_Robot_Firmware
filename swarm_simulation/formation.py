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

if __name__ == "__main__":
    # --- Visualization Setup ---
    GROUND_SIZE = 1.0
    robot_num = 10
    #x = y = np.linspace(0.9*GROUND_SIZE, 0.1*GROUND_SIZE, robot_num)
    cx = cy = 0.5
    R = 0.35
    th = np.arange(0, 2*np.pi, 2*np.pi/robot_num)
    x = cx + R * np.cos(th)
    y = cy + R * np.sin(th)
    dx = x - cx
    dy = y - cy
    #theta = np.arctan2(dy, dx) + np.pi / 2
    theta = np.zeros(th.shape)

    end = np.array([x, y, theta])
    sim = Formation(n_bots=robot_num, ground_size=GROUND_SIZE)
    sim.get_targ_config(end.T)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    ax.scatter(x, y, color="red", label="Endpoint")
    sim.sim(fig, ax)
