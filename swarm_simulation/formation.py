import numpy as np
import matplotlib.pyplot as plt
from setup import SwarmSimulation

d_0 = 0.01      # 1cm
k_a = 30      # tunning value k_alpha
def attr_f(p: np.ndarray, p_g: np.ndarray):
    d = np.linalg.norm(p - p_g)
    if d <= d_0:
        p_n = - 2 * k_a * (p - p_g)
    else:
        p_n = - 2 * k_a * (d_0 / d) * (p - p_g)
    return p_n

rho_0 = 0.10    # 5cm
k_r = 1e-4
def rep_f(p_f: np.ndarray, index: int):
    p = p_f[index].reshape(1, -1)
    p_co = np.concatenate((p_f[:index], p_f[index+1:]))
    rho = np.linalg.norm(p - p_co, axis=1).reshape(-1, 1)
    p_n = np.where(rho <= rho_0,
            k_r * ((1/rho - 1/rho_0).reshape(-1, 1) * (p - p_co)) / rho**3, 0)
    return p_n.sum(axis=0)

class Formation(SwarmSimulation):

    def update(self):
        self.t_ref += self.dt
        p_d = []
        theta_d = []
        for i in range(self.n_bots):
            p_a = attr_f(self.robots[i,:-1], self.conf[i,:-1])
            p_r = rep_f(self.robots[:,:-1], i)
            p_d.append(p_a + p_r)

        p_d = np.asarray(p_d)
        self.robots[:, :-1] += p_d * self.dt
        self.robots[:, -1] = np.atan2(p_d[:, 1], p_d[:,0])

        #print(np.linalg.norm(p_d))

    def get_targ_config(self, conf: np.ndarray):
        self.conf = conf

if __name__ == "__main__":
    # --- Visualization Setup ---
    GROUND_SIZE = 1.0
    robot_num = 10
    x = y = np.linspace(0.9*GROUND_SIZE, 0.1*GROUND_SIZE, robot_num)
    theta = np.zeros(robot_num)
    end = np.array([x, y, theta])
    sim = Formation(n_bots=robot_num, ground_size=GROUND_SIZE)
    sim.get_targ_config(end.T)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    sim.sim(fig, ax)
