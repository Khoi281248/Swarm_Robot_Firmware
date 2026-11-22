import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation

def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))
def compute_error(p_c: np.ndarray, p_r: np.ndarray):
    theta = p_c[2]
    T_e = np.array([[np.cos(theta), np.sin(theta), 0],
                    [-np.sin(theta), np.cos(theta), 0],
                    [0, 0, 1]])
    p_e = T_e @ (p_r - p_c)
    p_e[2] = wrap(p_e[2])
    x_e, y_e, theta_e = p_e
    return x_e, y_e, theta_e

class Formation(SwarmSimulation):

    def update(self):
        self.t_ref += self.dt
        for i in range(self.n_bots):
            x_e, y_e, theta_e = compute_error(self.robots[i], self.conf[i])
            omega_r = 0
            v_r = 0.1
            v_c = 2.0 * x_e + v_r * np.cos(theta_e)
            omega_c = omega_r + v_r * (100.0 * y_e + 20.0 * np.sin(theta_e))    
            th = self.robots[i, 2]
            th_mid = th + 0.5 * omega_c * self.dt
            self.robots[i] += np.array([v_c * np.cos(th_mid),
                            v_c * np.sin(th_mid),
                            omega_c]) * self.dt
            self.robots[i, 2] = wrap(self.robots[i, 2])

    def get_targ_config(self, conf: np.ndarray):
        self.conf = conf

if __name__ == "__main__":
    # --- Visualization Setup ---
    GROUND_SIZE = 1.0
    robot_num = 10
    x = y = np.linspace(0.9, 0.1, robot_num)
    theta = np.zeros(robot_num)
    end = np.array([x, y, theta])
    print(end.shape)
    sim = Formation(n_bots=robot_num, ground_size=GROUND_SIZE)
    sim.get_targ_config(end.T)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    sim.sim(fig, ax)
