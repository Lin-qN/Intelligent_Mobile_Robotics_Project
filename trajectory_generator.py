import numpy as np
from scipy.interpolate import CubicSpline
import matplotlib.pyplot as plt

"""
In this file, you should implement your trajectory generation class or function.
Your method must generate a smooth 3-axis trajectory (x(t), y(t), z(t)) that 
passes through all the previously computed path points. A positional deviation 
up to 0.1 m from each path point is allowed.

You should output the generated trajectory and visualize it. The figure must
contain three subplots showing x, y, and z, respectively, with time t (in seconds)
as the horizontal axis. Additionally, you must plot the original discrete path 
points on the same figure for comparison.

You are expected to write the implementation yourself. Do NOT copy or reuse any 
existing trajectory generation code from others. Avoid using external packages 
beyond general scientific libraries such as numpy, math, or scipy. If you decide 
to use additional packages, you must clearly explain the reason in your report.
"""

class TrajectoryGenerator:
    def __init__(self, path_points, time_interval=1.0):
        """
        Initialize the trajectory generator.
        :param path_points: List of discrete path points [(x1, y1, z1), (x2, y2, z2), ...].
        :param time_interval: Time interval between consecutive path points.
        """
        self.path_points = np.array(path_points)
        self.time_interval = time_interval
        self.times = np.arange(0, len(path_points) * time_interval, time_interval)

    def generate_trajectory(self):
        """
        Generate a smooth trajectory using cubic spline interpolation.
        :return: A dictionary containing time, x(t), y(t), and z(t).
        """
        x_points, y_points, z_points = self.path_points[:, 0], self.path_points[:, 1], self.path_points[:, 2]
        cs_x = CubicSpline(self.times, x_points)
        cs_y = CubicSpline(self.times, y_points)
        cs_z = CubicSpline(self.times, z_points)

        t_fine = np.linspace(self.times[0], self.times[-1], 500)
        trajectory = {
            "time": t_fine,
            "x": cs_x(t_fine),
            "y": cs_y(t_fine),
            "z": cs_z(t_fine)
        }
        return trajectory

    def visualize_trajectory(self, trajectory):
        """
        Visualize the generated trajectory and the original path points.
        :param trajectory: The generated trajectory dictionary.
        """
        fig, axs = plt.subplots(3, 1, figsize=(10, 8))
        labels = ['x(t)', 'y(t)', 'z(t)']
        for i, key in enumerate(['x', 'y', 'z']):
            axs[i].plot(trajectory["time"], trajectory[key], label='Generated Trajectory')
            axs[i].scatter(self.times, self.path_points[:, i], color='red', label='Path Points')
            axs[i].set_xlabel('Time (s)')
            axs[i].set_ylabel(labels[i])
            axs[i].legend()
            axs[i].grid()

        plt.tight_layout()
        plt.show()

# Example usage:
if __name__ == "__main__":

    path_points = [(0, 0, 0), (1, 2, 1), (2, 0, 2), (3, -1, 1), (4, 0, 0)]
    generator = TrajectoryGenerator(path_points)
    trajectory = generator.generate_trajectory()
    generator.visualize_trajectory(trajectory)
