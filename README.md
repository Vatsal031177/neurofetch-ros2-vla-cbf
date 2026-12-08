mkdir -p ~/rocket-3d-rl-ros2
cp ~/rocket_3d.py ~/rocket.rviz ~/rocket-3d-rl-ros2/ 2>/dev/null

cat << 'EOF' > ~/rocket-3d-rl-ros2/README.md
# 3D Self-Landing Rocket AI (ROS 2 + Evolutionary Neural Network)

A zero-dependency 3D rocket launch and propulsive landing simulation built in **ROS 2** and visualized in **RViz2**. Instead of relying on heavy 3D physics engines or gigabytes of deep-learning dependencies, this project uses a lightweight **Evolutionary Neural Network (Genetic Algorithm)** implemented purely in `numpy` to learn 3D thrust-vector control from scratch.

## Key Features
* **End-to-End 3D Flight Control:** Learns both vertical ascent to a target apogee (`25m`) and active 3D propulsive descent onto the landing pad (`0, 0, 0`).
* **3-Axis Gimbal & Throttle Policy:** A feedforward neural network (`11 -> 16 -> 3`) outputs continuous main engine throttle and 2-axis thrust-vectoring gimbal commands in real time.
* **Multi-Part 3D RViz2 Visualization:** Renders the fuselage, nose cone, 4 landing legs, dynamic exhaust plume, and color-coded landing pad (`blue` during launch, `green` during terminal landing).
* **VMware & CPU Friendly:** Requires **0 MB** of external ML downloads—trains 100 generations in ~15 seconds on standard CPUs.

## Quick Start

### 1. Prerequisites
* Ubuntu 22.04 / 24.04 with **ROS 2** (Humble, Iron, or Jazzy)
* Python 3 & `numpy`

### 2. Launch the 3D Visualizer (Terminal 1)
```bash
source /opt/ros/\$(ls /opt/ros | head -n 1)/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
rviz2 -d rocket.rviz
```

### 3. Train & Fly the Rocket AI (Terminal 2)
```bash
source /opt/ros/\$(ls /opt/ros | head -n 1)/setup.bash
python3 rocket_3d.py
```
Wait ~15 seconds for the 100-generation evolutionary training to finish, then watch the trained autopilot execute continuous 3D launches and soft landings in RViz2.

## ROS 2 Interface

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/rocket_3d_viz` | `visualization_msgs/msg/MarkerArray` | Publishes 3D rocket mesh primitives, exhaust plume, and landing pad markers |
EOF

ls -la ~/rocket-3d-rl-ros2
