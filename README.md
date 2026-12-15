# SESASR — Sensors, Embedded Systems and Algorithms for Service Robotics

**Politecnico di Torino — A.Y. 2026/27**  
**Lecturer:** Prof. Mauro Martini (PIC4SeR)  
**Group 208:** André Sebastián Luévano Ávila, Erfan Saremi, Filippo Verzini, Fernando Velilla Hurtado

This repository contains the ROS 2 Humble packages, experimental datasets, analysis scripts, and technical reports developed for **Laboratories 01–04** of the **SESASR** course, progressing from core ROS 2 communication concepts to Gazebo simulation, sim-to-real deployment of reactive obstacle avoidance on a physical **TurtleBot3 Burger**, and probabilistic **Extended Kalman Filter (EKF)** localization with multi-sensor fusion.

- **Report 01 (Labs 02–03 — Bump & Go & Sim-to-Real Deployment):** [208_Report01.pdf](lab_report/208_Report01.pdf)
- **Report 02 (Labs 04–06 — EKF Localization & Sensor Fusion):** [208_Report02.pdf](lab_report/208_Report02.pdf)

---

## Repository Structure (Labs 01–04)

```text
SESASR/
├── lab01_pkg/          # Lab 01: ROS 2 publisher/subscriber nodes (controller, localization, reset)
├── lab02_pkg/          # Labs 02–03: Reactive Bump & Go controllers (Gazebo & physical TurtleBot3)
├── lab03_data/         # Lab 03: Real-robot rosbag, plotting notebook, and experimental figures
├── lab04_pkg/          # Lab 04: Probabilistic models, 3-state EKF, 5-state Extended EKF, launch files
├── lab04_data/         # Lab 04: Simulation & real-robot rosbags, CSV results, metrics notebook, figures
├── lab_report/         # Course technical reports (208_Report01.pdf, 208_Report02.pdf)
└── requirements.txt    # Python dependencies for probabilistic models & offline analysis
```

---

## Setup & Prerequisites

### Dependencies

- **OS & ROS 2:** Ubuntu 22.04 with **ROS 2 Humble**
- **Course Packages** (in the same ROS 2 workspace `src/` folder):
  - [`turtlebot3_simulations`](https://github.com/SESASR-Course/turtlebot3_simulations) (Gazebo Classic / Gazebo Fortress worlds for `lab02` and `lab04`)
  - [`turtlebot3_perception`](https://github.com/SESASR-Course/turtlebot3_perception) (landmark messages, camera & AprilTag detection)
- **Additional ROS 2 Packages:**
  ```bash
  sudo apt update
  sudo apt install -y \
    ros-humble-gazebo-ros \
    ros-humble-rviz2 \
    ros-humble-tf-transformations \
    ros-humble-rmw-zenoh-cpp \
    ros-humble-rqt-robot-steering
  ```
- **Python Analysis & Modeling Packages:**
  ```bash
  pip install -r requirements.txt
  ```

### Building the Workspace

From the root of your ROS 2 workspace (e.g., `~/sesasr_course/lab_ros2_ws`):

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y -r
colcon build --symlink-install
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

---

## Running ROS 2 Programs: Simulation vs. Physical Robot

### 1. Simulation (Gazebo)

1. Source ROS 2 and your workspace, and set the robot model:
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/sesasr_course/lab_ros2_ws/install/setup.bash
   export TURTLEBOT3_MODEL=burger
   ```
2. Launch the desired Gazebo world (use `turtlebot3_ignition` instead of `turtlebot3_gazebo` on ARM64 Macs running Gazebo Fortress):
   ```bash
   # Lab 02 maze world
   ros2 launch turtlebot3_gazebo lab02.launch.py

   # Lab 04 landmark localization world
   ros2 launch turtlebot3_gazebo lab04.launch.py
   ```
3. *(Optional)* Visualize sensor data and TF frames in RViz2 or drive manually with keyboard teleoperation:
   ```bash
   ros2 launch turtlebot3_bringup rviz2.launch.py
   ros2 run turtlebot3_teleop teleop_keyboard
   ```
4. Launch your package node(s) with simulated time enabled (`--ros-args -p use_sim_time:=true`), and record rosbags when needed (`ros2 bag record ...`).

### 2. Physical Robot (TurtleBot3 Burger)

The laboratory uses a **TurtleBot3 Burger** differential-drive robot (`138 × 178 × 192 mm`, `~1 kg`) equipped with two **DYNAMIXEL XM430-W210** servos (wheel radius `r = 33 mm`, track width `b = 160 mm`), an **LDS-02** 360° LiDAR (`~5 Hz`, `0.12–3.5 m`), an **OpenCR 1.0** board (publishing `/odom` at `30 Hz`), and an onboard SBC running ROS 2 Humble.

Because UDP multicast is blocked on the laboratory Wi-Fi, ROS 2 communication uses **Eclipse Zenoh** (`rmw_zenoh_cpp`) over a point-to-point TCP connection (port `7447`).

#### On the Robot PC (via SSH: `ssh students@192.168.10.1XX`)

1. Verify `~/.bashrc` exports (replace `X` with your robot number):
   ```bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   export TURTLEBOT3_MODEL=burger
   export LDS_MODEL=LDS-02
   export ROS_DOMAIN_ID=X
   # Only when using a camera (Lab 04):
   # export CAMERA_MODEL=realsense   # or oakd
   ```
2. Start the Zenoh router (keep running in a dedicated terminal; start only once):
   ```bash
   ros2 run rmw_zenoh_cpp rmw_zenohd
   ```
3. Power on the OpenCR board (12 V supply on desk with wheels lifted, or 3S LiPo battery on the arena) and launch the hardware bringup stack (OpenCR bridge, LiDAR driver, TF publisher):
   ```bash
   ros2 launch turtlebot3_bringup robot.launch.py
   ```
4. For **Lab 04 (AprilTag localization)**, also launch camera and AprilTag detection in two separate terminals:
   ```bash
   ros2 launch turtlebot3_perception camera.launch.py
   ros2 launch turtlebot3_perception apriltag.launch.py
   ```

#### On Your Host PC

1. Configure Zenoh client mode to connect to the robot (`192.168.10.1XX`):
   ```bash
   export ROS_DOMAIN_ID=X
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.10.1XX:7447"]'
   ```
2. Start a local Zenoh daemon (`ros2 run rmw_zenoh_cpp rmw_zenohd`), verify connectivity with `ros2 topic list`, and run your control/localization nodes (with `use_sim_time:=false`) or visualize via `ros2 launch turtlebot3_bringup rviz2.launch.py`.

---

## Lab Summaries & Report Highlights

### Lab 01 — ROS 2 Basic Concepts (`lab01_pkg`)

Introduces core ROS 2 architecture: nodes, topics, message types, publisher/subscriber callbacks, timers, and topic remapping.

- **`controller`** (`controller_member_function.py`): Publishes `geometry_msgs/Twist` commands on `/cmd_vel` at `1 Hz` driving an expanding square-spiral velocity pattern (`+x`, `+y`, `-x`, `-y`, incrementing segment length `N` each full cycle).
- **`localization`** (`localization_member_function.py`): Subscribes to `/cmd_vel`, integrates linear displacements into a 2D `geometry_msgs/Pose`, and publishes on `/pose`.
- **Reset Loop Extension (`reset_node`, `controller_reset`, `localization_reset`)**: `reset_node` monitors `/pose` and publishes `True` on `/reset` (`std_msgs/Bool`) whenever Euclidean distance from the origin exceeds `6.0 m`, resetting both the controller cycle (`N = 1`) and the estimated pose back to `(0, 0)`.

#### Running Lab 01

```bash
# Basic controller + dead-reckoning localization (two terminals)
ros2 run lab01_pkg controller
ros2 run lab01_pkg localization

# With automatic distance-based reset (three terminals)
ros2 run lab01_pkg controller_reset
ros2 run lab01_pkg localization_reset
ros2 run lab01_pkg reset_node
```

---

### Lab 02 — Gazebo Simulation & Reactive Bump & Go Controller (`lab02_pkg`)

Introduces ROS 2 parameters, launch files, Gazebo simulation, RViz2 visualization, and LiDAR (`sensor_msgs/LaserScan`) processing to navigate a wall-bounded maze toward a target.

Three controller iterations were developed in `lab02_pkg`:

| Executable | Feedback | Turning Strategy | Notes |
| --- | --- | --- | --- |
| `controller` | `/scan` | Fixed timed `±90°` turns (`π/4 rad/s` for `2 s`) | Initial open-loop turning prototype |
| `bumpngo` | `/scan` | Fixed-direction turning with hysteresis (`0.40 m` / `0.60 m`) | Chooses left vs. right from average lateral clearance |
| `bumpngo_odom` | `/scan` + `/odom` | Adaptive direction search + proportional yaw control | Hardware-robust final controller deployed in Lab 03 |

#### Running Lab 02 (Simulation)

```bash
# Terminal 1: Start Gazebo maze world
ros2 launch turtlebot3_gazebo lab02.launch.py

# Terminal 2: Run the odometry-based Bump & Go controller
ros2 run lab02_pkg bumpngo_odom --ros-args -p max_vel:=0.18 -p max_w:=1.0 -p frequency:=80.0
```

---

### Lab 03 — Physical TurtleBot3 Deployment & Report 01 Summary (`lab02_pkg`, `lab03_data`)

> **Full Report:** [Report 01 — Reactive Obstacle Avoidance on a Physical TurtleBot3: Odometry-Based Heading Control and Sim-to-Real Deployment](lab_report/208_Report01.pdf)

Lab 03 bridges the **sim-to-real gap** by deploying `bumpngo_odom` onto a physical TurtleBot3 Burger navigating a cardboard-box arena maze.

#### Sim-to-Real Adaptations

Three critical modifications were required to port the simulation controller to real hardware:

| Issue | Simulation (Gazebo) | Physical Robot (TurtleBot3 Burger) |
| --- | --- | --- |
| **Pose feedback** | Perfect ground truth on `/ground_truth` | Wheel odometry only on `/odom` |
| **Sensor QoS** | Default (`Reliable`) | `Best-Effort` (`qos_profile_sensor_data`) on `/scan` and `/odom` |
| **LiDAR array size** | Fixed (`N = 360`) | Variable (`N ∈ [300, 360]`) due to LDS-02 motor speed fluctuations |

- **Dynamic LiDAR indexing:** Instead of hardcoding array indices, each bearing $\phi$ is mapped dynamically using scan metadata: $k(\phi) = \mathrm{round}((\phi - \alpha_{\min}) / \Delta\alpha)$ with modular wraparound, while `inf`/`NaN` readings are replaced with $r_{\max} = 3.5\text{ m}$.

#### Controller Architecture

The node runs at `80 Hz` as a two-state Finite State Machine (`FORWARD` / `TURNING`):

<p align="center">
  <img src="lab03_data/img/fig_fsm_diagram.png" alt="Two-state FSM of the Bump and Go Controller" width="75%"/>
</p>

- **Front Clearance & Hysteresis:** Computes the 20th percentile of a `60°` front cone to reject single-ray outliers. Enters `TURNING` when $d_{\text{front}} < d_{\text{enter}} = 0.30\text{ m}$ and searches for escape paths with clearance exceeding $d_{\text{exit}} = 0.40\text{ m}$ to prevent chattering.
- **Adaptive Direction Search:** Scans symmetrically from `±15°` to `±180°` in `5°` increments using a `60°` window, selecting the nearest clear corridor (preferring greater clearance, or reversing `180°` if completely boxed in).
- **Proportional Heading Control:** Converts the selected relative angle $\phi_{\text{rel}}$ to a wrapped target yaw $\theta_{\text{ref}}$ and drives $\omega = \mathrm{clip}(K_\omega e_\theta, -\omega_{\max}, \omega_{\max})$ with $K_\omega = 5\text{ s}^{-1}$, $\omega_{\max} = 1.0\text{ rad/s}$, and $v_{\max} = 0.18\text{ m/s}$, returning to `FORWARD` once $|e_\theta| < 0.05\text{ rad}$ (`≈ 2.9°`).

#### Experimental Results on the Real Robot

<p align="center">
  <img src="lab03_data/img/maze_timeline.png" alt="Real TurtleBot3 obstacle avoidance sequence in the cardboard maze" width="90%"/>
</p>

<p align="center">
  <img src="lab03_data/img/signals.png" alt="Velocity commands and yaw profile during autonomous run" width="48%"/>
  <img src="lab03_data/img/odometry_laser_map.png" alt="Reconstructed 2D odometry trajectory and LiDAR scan map" width="48%"/>
</p>

- **Smooth Tracking & Navigation:** The robot navigated the entire cardboard maze without collisions; proportional yaw control converged smoothly without overshoot within `~1.5 s` per turn.
- **Odometry Drift Analysis:** Offline projection of LiDAR scans onto the odometry trajectory reconstructed the maze outline (`(5.90, 3.38) m` → `(2.40, 3.93) m`), but revealed growing drift from systematic errors (unequal wheel radii, effective wheelbase variation) and non-systematic errors (wheel slip on smooth linoleum, caster drag). Because heading errors propagate linearly with travel distance ($\|\mathbf{e}_{\text{pos}}\| \approx D |\delta\theta|$, e.g., a `3°` turn error creates `0.26 m` of lateral drift after `5 m`), pure wheel odometry is insufficient for long-term localization—motivating the EKF in Lab 04.

#### Running Lab 03 (Physical Robot)

```bash
# On Robot PC (after starting rmw_zenohd and robot.launch.py) or Host PC:
ros2 run lab02_pkg bumpngo_odom

# Optional: record telemetry for offline analysis
ros2 bag record /scan /odom /cmd_vel
```

---

### Lab 04 (Labs 04–06) — EKF Localization & Report 02 Summary (`lab04_pkg`, `lab04_data`)

> **Full Report:** [Report 02 — Extended Kalman Filter Localization on a TurtleBot3: Landmark-Based State Estimation and Multi-Sensor Fusion](lab_report/208_Report02.pdf)

Lab 04 implements a probabilistic localization pipeline combining velocity-based motion prediction with range-bearing observations of known landmarks, validated in Gazebo and deployed on real TurtleBot3 data.

#### Task 0 — Probabilistic Motion & Landmark Models

- **Velocity Motion Model (`velocity_motion_model.py`):** Samples 500 future poses from $\mathbf{x}_0 = [2, 4, 0]^\top$ under constant input $\mathbf{u} = [1.8, 1]^\top$ ($\Delta t = 0.5\text{ s}$) across linear, angular, and combined uncertainty profiles. Linear noise stretches travel distance, angular noise bends curvature and heading, and the rotational drift term $\hat{\gamma}$ increases final heading spread.
- **Landmark Measurement Model (`landmark_model.py`):** Implements forward range-bearing generation $h(\mathbf{x}, \mathbf{m})$ and inverse pose sampling (1,000 samples around landmark `[5, 2]`). A single range-bearing observation produces an **annular distribution** of infinitely many admissible robot poses—illustrating why a motion prior and repeated detections are necessary.
- **Symbolic Jacobians (`jacobian_models.py`):** Computes exact motion Jacobians ($\mathbf{G}, \mathbf{V}$) and measurement Jacobians ($\mathbf{H}$) symbolically with SymPy and compiles fast numerical evaluators via `lambdify`.

<p align="center">
  <img src="lab04_data/img/task0_motion_sampling.png" alt="Velocity motion model sampling under three uncertainty configurations" width="44%"/>
  <img src="lab04_data/img/landmark_baseline.png" alt="Inverse landmark sampling annular pose distribution" width="52%"/>
</p>

#### Tasks 1 & 2 — 3-State EKF vs. 5-State Extended EKF (Gazebo Simulation)

Two ROS 2 localization nodes run prediction at `20 Hz` ($\Delta t = 0.05\text{ s}$) with Joseph-form covariance updates and angle wrapping to $[-\pi, \pi)$:

- **Task 1 — `ekf` (`/ekf`):** Estimates the 3-DOF pose $\boldsymbol{\mu} = [x, y, \theta]^\top$, predicting from `/odom` velocities ($\sigma_v = 0.05\text{ m/s}$, $\sigma_\omega = 2^\circ/\text{s}$) and updating asynchronously on `/landmarks` range-bearing observations ($\sigma_r = 0.1\text{ m}$, $\sigma_\phi = 5^\circ$).
- **Task 2 — `ekf_extended` (`/ekf_ext`):** Augments the state to $\boldsymbol{\mu} = [x, y, \theta, v, \omega]^\top$ to fuse three asynchronous measurement sources: `/landmarks` (pose), `/odom` wheel-encoder velocities ($\sigma_{v,\text{odom}} = 0.05\text{ m/s}$, $\sigma_{\omega,\text{odom}} = 0.04\text{ rad/s}$), and `/imu` gyroscope yaw rate ($\sigma_{\omega,\text{imu}} = 0.02\text{ rad/s}$).

To evaluate convergence robustness, both filters were initialized at the origin $\boldsymbol{\mu}_0 = [0, 0, 0]^\top$ while the simulated robot started at $[-2, -0.5, 0]^\top$. Both filters rapidly locked onto ground truth after receiving landmark observations:

<p align="center">
  <img src="lab04_data/img/trajectory_comparison_ekf.png" alt="Simulation trajectory comparison for 3-state EKF" width="48%"/>
  <img src="lab04_data/img/trajectory_comparison_ekf_ext.png" alt="Simulation trajectory comparison for 5-state Extended EKF" width="48%"/>
</p>

| Metric (vs. `/ground_truth`) | 3-State EKF (`/ekf`) | 5-State Extended EKF (`/ekf_ext`) | Relative Change |
| --- | ---: | ---: | ---: |
| **MAE (m)** | `0.067505` | `0.065098` | `-3.6%` |
| **MSE (m²)** | `0.028301` | `0.030513` | `+7.8%` |
| **RMSE (m)** | `0.168228` | `0.174679` | `+3.8%` |

Both filters achieved nearly identical accuracy (`< 4%` difference in MAE/RMSE), with the initial convergence transient dominating squared-error metrics.

#### Task 3 — Physical TurtleBot3 Deployment (AprilTags)

In Task 3, the pipeline was evaluated on a `~238 s` physical TurtleBot3 recording in a mapped arena with nine known **AprilTag (`36h11`, `0.16 m`)** landmarks detected via `turtlebot3_perception` (`/camera/landmarks` remapped to `/landmarks`). Only `~53%` of landmark messages contained detections (`1.26` tags per non-empty frame on average), requiring the EKF to bridge blind intervals via odometry prediction.

<p align="center">
  <img src="lab04_data/img/trajectory_comparison_ekf_real.png" alt="Real TurtleBot3 trajectory comparison overlaid on arena map with AprilTag landmarks" width="90%"/>
</p>

- **Qualitative Validation:** Although no ground truth exists on the real robot, overlaying both paths on the arena occupancy map reveals that **raw wheel odometry drifts (`~0.6 m` final separation) and cuts through an occupied obstacle region**, whereas the **3-state EKF** uses AprilTag updates to stay consistent with the physical map and free space.

#### Running Lab 04

> **Note on Landmark Maps:** `lab04_pkg/lab04_pkg/ekf.py` and `ekf_extended.py` contain both the **Gazebo simulation landmark coordinates** (IDs `11–33`, commented out by default) and the **physical robot AprilTag coordinates** (IDs `0, 1, 2, 4, 6, 7, 10, 11, 14`, currently active). Uncomment the appropriate `self.landmarks_map` dictionary before rebuilding when switching between Gazebo and the real robot.

- **Task 0 (Standalone Probabilistic Model Plots & Jacobians):**
  ```bash
  python3 lab04_pkg/lab04_pkg/velocity_motion_model.py
  python3 lab04_pkg/lab04_pkg/landmark_model.py
  python3 lab04_pkg/lab04_pkg/jacobian_models.py
  ```

- **Tasks 1 & 2 (Gazebo Simulation + EKF & Extended EKF + Rosbag Recording):**
  ```bash
  # Terminal 1: Launch Gazebo landmark world
  ros2 launch turtlebot3_gazebo lab04.launch.py

  # Terminal 2: Launch both EKF nodes and record topics to lab04_data/
  ros2 launch lab04_pkg lab04.launch.py use_sim_time:=true

  # Terminal 3: Teleoperate the robot around the landmarks
  ros2 run turtlebot3_teleop teleop_keyboard
  ```

- **Task 3 — Offline Replay of Real-Robot Rosbag:**
  ```bash
  # Replays lab04_data/rosbag_task3 with /camera/landmarks:=/landmarks, runs EKF nodes, and records output
  ros2 launch lab04_pkg lab04_task3.launch.py use_sim_time:=true
  ```

- **Task 3 — Live on the Physical TurtleBot3:**
  ```bash
  # On Robot PC (in separate terminals, after rmw_zenohd):
  ros2 launch turtlebot3_bringup robot.launch.py
  ros2 launch turtlebot3_perception camera.launch.py
  ros2 launch turtlebot3_perception apriltag.launch.py

  # On Robot PC or Host PC (real clock, remapping /camera/landmarks -> /landmarks):
  ros2 run lab04_pkg ekf --ros-args -p use_sim_time:=false -r /landmarks:=/camera/landmarks
  # Or for the 5-state Extended EKF:
  ros2 run lab04_pkg ekf_extended --ros-args -p use_sim_time:=false -r /landmarks:=/camera/landmarks
  ```
