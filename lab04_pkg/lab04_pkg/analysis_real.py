import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path


BASE_DIR = Path(__file__).resolve().parents[2]
IMG_DIR = BASE_DIR / "lab04_data" / "img"
IMG_DIR.mkdir(parents=True, exist_ok=True)
MAP_IMAGE = plt.imread(
    BASE_DIR / "lab04_data" / "task3_run_data" / "landmarks.png"
)
MAP_EXTENT = (
    -3.215406416557943,
    9.984593583442057,
    -1.3258703942935797,
    8.67412960570642,
)


def save_plot(name):
    plt.savefig(IMG_DIR / f"{name}_real.png", dpi=300, bbox_inches="tight")


def add_map_background():
    plt.imshow(
        MAP_IMAGE,
        extent=MAP_EXTENT,
        origin="upper",
        alpha=0.55,
        interpolation="nearest",
        zorder=0,
    )


path = BASE_DIR / "lab04_data" / "results_real" / "rosbag2_2026_11_30-16_06_33"

odom = pd.read_csv(path / "odom.csv")
ekf = pd.read_csv(path / "ekf.csv")
ekf_ext = pd.read_csv(path / "ekf_ext.csv")

landmarks_map = {
    0: (4.927, 0.772),
    1: (3.758, 1.431),
    2: (1.851, 0.379),
    4: (1.616, -0.025),
    6: (2.609, 0.239),
    7: (3.924, 0.599),
    10: (1.150, 1.227),
    11: (3.058, 0.159),
    14: (4.179, 0.324),
}

x_landmarks = [pos[0] for pos in landmarks_map.values()]
y_landmarks = [pos[1] for pos in landmarks_map.values()]

#-----------------
x_odom = odom["x"].to_numpy()
y_odom = odom["y"].to_numpy()

x_ekf = ekf["x"].to_numpy()
y_ekf = ekf["y"].to_numpy()

x_ekf_ext = ekf_ext["x"].to_numpy()
y_ekf_ext = ekf_ext["y"].to_numpy()

trajectory_x = np.concatenate((x_odom, x_ekf, x_ekf_ext, x_landmarks))
trajectory_y = np.concatenate((y_odom, y_ekf, y_ekf_ext, y_landmarks))
x_margin = 0.25
y_margin = 0.25
trajectory_xlim = (
    trajectory_x.min() - x_margin,
    trajectory_x.max() + x_margin,
)
trajectory_ylim = (
    trajectory_y.min() - y_margin,
    trajectory_y.max() + y_margin,
)
trajectory_figsize = (
    12,
    12 * (trajectory_ylim[1] - trajectory_ylim[0])
    / (trajectory_xlim[1] - trajectory_xlim[0]),
)


def set_trajectory_view():
    ax = plt.gca()
    ax.set_xlim(trajectory_xlim)
    ax.set_ylim(trajectory_ylim)
    ax.set_aspect("equal", adjustable="box")


#------ Trajectory EKF
plt.figure(figsize=trajectory_figsize)
add_map_background()

plt.plot(x_odom, y_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(x_ekf, y_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.scatter(x_landmarks, y_landmarks,
            color="black", marker="s", s=70,
            label="Landmarks", zorder=5)

plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("Robot Trajectory Comparison - EKF")

set_trajectory_view()
plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("trajectory_comparison_ekf")

# #------- theta vs t
# t_odom = odom["bag_elapsed"].to_numpy()
# theta_odom = odom["yaw"].to_numpy()

# t_ekf = ekf["bag_elapsed"].to_numpy()
# theta_ekf = ekf["yaw"].to_numpy()

# t_gt = ground_truth["bag_elapsed"].to_numpy()
# theta_gt = ground_truth["yaw"].to_numpy()

#===========================================

t_odom = odom["time"].to_numpy()
theta_odom = odom["yaw"].to_numpy()

t_ekf = ekf["time"].to_numpy()
theta_ekf = ekf["yaw"].to_numpy()

t_ekf_ext = ekf_ext["time"].to_numpy()
theta_ekf_ext = ekf_ext["yaw"].to_numpy()

t0 = min(t_odom[0], t_ekf[0], t_ekf_ext[0])

#---------Orientation vs Time EFK

t_odom = t_odom - t0
t_ekf = t_ekf - t0

plt.figure(figsize=(10, 5))

plt.plot(t_odom, theta_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, theta_ekf, color="green",
         label="EKF", linewidth=1.5)


plt.xlabel("Time [s]")
plt.ylabel(r"$\theta$ [rad]")
plt.title("Robot Orientation Comparison EKF")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("orientation_comparison_ekf")

#------- X vs t EFK
plt.figure(figsize=(10, 5))

plt.plot(t_odom, x_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, x_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.xlabel("Time [s]")
plt.ylabel("X [m]")
plt.title("Robot X Position Comparison EKF")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("x_position_comparison_ekf")

#-------- Y vs t EFK
plt.figure(figsize=(10, 5))

plt.plot(t_odom, y_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, y_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.xlabel("Time [s]")
plt.ylabel("Y [m]")
plt.title("Robot Y Position Comparison EKF")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("y_position_comparison_ekf")

#------ Trajectory EKF Extended
plt.figure(figsize=trajectory_figsize)
add_map_background()

plt.plot(x_odom, y_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(x_ekf, y_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.plot(x_ekf_ext, y_ekf_ext, color="tab:orange",
         label="EKF Extended", linewidth=1.5)

plt.scatter(x_landmarks, y_landmarks,
            color="black", marker="s", s=70,
            label="Landmarks", zorder=5)

plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("Robot Trajectory Comparison - EKF and EKF Extended")

set_trajectory_view()
plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("trajectory_comparison_ekf_and_ekf_ext")

#------- Orientation vs time EKF Extended
t_ekf_ext = t_ekf_ext - t0

plt.figure(figsize=(10, 5))

plt.plot(t_odom, theta_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, theta_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.plot(t_ekf_ext, theta_ekf_ext, color="tab:orange",
         label="EKF Extended", linewidth=1.5)

plt.xlabel("Time [s]")
plt.ylabel(r"$\theta$ [rad]")
plt.title("Robot Orientation Comparison - EKF and EKF Extended")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("orientation_comparison_ekf_and_ekf_ext")

#------- X vs t EFK Extended
plt.figure(figsize=(10, 5))

plt.plot(t_odom, x_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, x_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.plot(t_ekf_ext, x_ekf_ext, color="tab:orange",
         label="EKF Extended", linewidth=1.5)

plt.xlabel("Time [s]")
plt.ylabel("X [m]")
plt.title("Robot X Position Comparison - EKF and EKF Extended")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("x_position_comparison_ekf_and_ekf_ext")

#-------- Y vs t EFK Extended
plt.figure(figsize=(10, 5))

plt.plot(t_odom, y_odom, color="blue",
         label="Odometry", linewidth=1.5)

plt.plot(t_ekf, y_ekf, color="green",
         label="EKF", linewidth=1.5)

plt.plot(t_ekf_ext, y_ekf_ext, color="tab:orange",
         label="EKF Extended", linewidth=1.5)

plt.xlabel("Time [s]")
plt.ylabel("Y [m]")
plt.title("Robot Y Position Comparison - EKF and EKF Extended")

plt.grid(True)
plt.legend()
plt.tight_layout()
save_plot("y_position_comparison_ekf_and_ekf_ext")

plt.show()
