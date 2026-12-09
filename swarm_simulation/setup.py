import numpy as np

import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation
print("Numpy version that being used in this project: 2.5.4")
print("This machine's numpy version:", np.__version__)

# Robot footprint, see the mechanical design chapter
ROBOT_RADIUS = 0.042            # half of the robot width, wheels included [m]
SAFE_MARGIN = 0.016             # extra clearance [m]
D_SAFE = 2 * ROBOT_RADIUS + SAFE_MARGIN     # min centre-to-centre distance [m]
V_MAX = 0.14                    # working speed, 80% of the GA12-N20 100 rpm rated speed [m/s]


class SwarmSimulation:
    def __init__(self, n_bots: int = 1, ground_size: float = 1.0):
        self.ground_size = ground_size
        self.dt = 0.01
        self.t_ref = 0.0
        self.n_bots = n_bots

        # Initialize robots in two rows at the bottom of the ground
        per_row = int(np.ceil(n_bots / 2))
        xs = np.linspace(0.14, 0.86, per_row) * ground_size
        ys = np.array([0.10, 0.25]) * ground_size
        theta_i = np.pi/2
        self.robots = np.asarray(
                [[xs[i % per_row], ys[i // per_row], theta_i] for i in range(n_bots)])
        if self.min_distance() < D_SAFE:
            raise ValueError(f"{n_bots} robots do not fit in the initial layout")

    def min_distance(self):
        """Smallest centre-to-centre distance between any two robots."""
        p = self.robots[:, :2]
        d = np.linalg.norm(p[:, None] - p[None], axis=2)
        np.fill_diagonal(d, np.inf)
        return d.min()

    def update(self):
        self.t_ref += self.dt
        # Update random posture - implement algorithm in this
    
    def sim(self, fig, ax, save=None, duration=None, fps=25):
        """Animate the simulation. With save = a file path (e.g. .mp4), render
        `duration` seconds of simulated time at `fps` (real time) to that file
        instead of showing the window."""
        # Scatter plot for robot positions and quiver for orientations (theta)
        scat = ax.scatter([], [], s=300, c='black', label='Robots')
        quiver = ax.quiver(
                np.empty(self.n_bots), np.empty(self.n_bots), 
                np.empty(self.n_bots), np.empty(self.n_bots), 
                color='red', scale=20, width=0.005)
        
        def init():
            scat.set_offsets(np.empty((0, 2)))
            return scat
        
        steps = max(1, round(1 / (fps * self.dt))) if save else 1

        def animate(frame):
            for _ in range(steps):
                self.update()

            # Extract positions and orientations
            x, y, theta = self.robots.T
            u = np.cos(theta)
            v = np.sin(theta)
            theta = np.degrees(theta)

            # Update scatter plot
            scat.set_offsets(np.column_stack([x, y]))
            
            # Update directional arrows (quiver)
            quiver.set_offsets(np.column_stack([x, y]))
            quiver.set_UVC(u, v)
            
            return scat, quiver
        
        ax.legend(loc='upper right')
        if save:
            frames = int(round(duration / (steps * self.dt)))
            ani = animation.FuncAnimation(fig, animate, init_func=init, frames=frames, blit=False)
            ani.save(save, writer='ffmpeg', fps=fps, dpi=150)
            plt.close(fig)
        else:
            ani = animation.FuncAnimation(fig, animate, init_func=init, frames=1000, interval=10, blit=False)
            plt.show()


if __name__ == "__main__":
    # --- Visualization Setup ---
    GROUND_SIZE = 1.0
    sim = SwarmSimulation(n_bots=10, ground_size=GROUND_SIZE)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, GROUND_SIZE)
    ax.set_ylim(0, GROUND_SIZE)
    ax.set_aspect('equal')
    ax.set_title("Swarm Simulation")
    ax.set_xlabel("x"); ax.set_ylabel("y")
    sim.sim(fig, ax)
