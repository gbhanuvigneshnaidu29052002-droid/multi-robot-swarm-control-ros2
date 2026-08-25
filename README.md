# 🤖 Multi-Robot Swarm & Dynamic Formation Control System

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-11-orange.svg)](http://gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.10-yellow.svg)](https://www.python.org/)

A distributed multi-agent swarm robotics and dynamic formation control framework developed for **TurtleBot3** differential-drive mobile robots in **ROS 2 (Humble)** and **Gazebo**.

The platform combines **Reynolds Flocking Rules**, **Khatib Artificial Potential Fields (APF)**, and **Proximity-Based Greedy/Hungarian Slot Allocation** to achieve autonomous formation generation, dynamic shape morphing, role switching, waypoint navigation, and continuous reactive obstacle avoidance.

---

## 📸 Simulation & Telemetry Showcase

| **Line Formation (Gazebo)** | **Triangle (Vee) Formation (Gazebo)** |
| :---: | :---: |
| ![Line Formation](docs/images/gazebo_line_formation.png) | ![Triangle Formation](docs/images/gazebo_triangle_formation.png) |

| **Obstacle Avoidance (Gazebo)** | **Live 3D RViz Telemetry & Slot Vectors** |
| :---: | :---: |
| ![Obstacle Avoidance](docs/images/gazebo_obstacle_avoidance.png) | ![RViz Visualizations](docs/images/rviz_telemetry_visualizations.png) |

---

## 🌟 Key Features

- **Dynamic Formation Morphing**: Real-time geometric synthesis of 4 distinct formations (**Line**, **Triangle/Vee**, **Square**, **Circle**).
- **Continuous Obstacle Avoidance**: Khatib Artificial Potential Fields (APF) active across **all operational profiles** using 360° 2D LiDAR range data (`sensor_msgs/msg/LaserScan`).
- **Reynolds Flocking Behaviors**: Distributed separation, velocity alignment, and centroid cohesion for natural swarm dynamics.
- **Optimized Role & Slot Assignment**: Greedy minimum-Euclidean-distance assignment matrix to eliminate trajectory crossings and minimize travel energy.
- **Decentralized Differential Drive Kinematics**: Heading-aligned linear/angular velocity mapping ensuring smooth vehicle motion.
- **Live 3D Telemetry & Visualizations**: Dynamic RViz2 markers rendering centroid spheres, target destination poles, formation slot cubes, ID labels, heading arrows, assignment vectors, and color-coded LiDAR scans.

---

## 📐 Mathematical Formulation

### 1. Reynolds Swarm Forces
For agent $i$ with position $\mathbf{p}_i$ and velocity $\mathbf{v}_i$:

- **Separation Force ($\mathbf{v}_{\text{sep}}$)** (Collision avoidance among neighbors):
  $$\mathbf{v}_{\text{sep}} = \sum_{j \ne i, \|\mathbf{p}_i - \mathbf{p}_j\| < d_{\text{safe}}} \frac{\mathbf{p}_i - \mathbf{p}_j}{\|\mathbf{p}_i - \mathbf{p}_j\|^2}$$

- **Alignment Force ($\mathbf{v}_{\text{alg}}$)** (Velocity matching):
  $$\mathbf{v}_{\text{alg}} = \frac{1}{N_i} \sum_{j \in \mathcal{N}_i} \mathbf{v}_j$$

- **Cohesion Force ($\mathbf{v}_{\text{coh}}$)** (Swarm centering):
  $$\mathbf{v}_{\text{coh}} = \left( \frac{1}{N_i} \sum_{j \in \mathcal{N}_i} \mathbf{p}_j \right) - \mathbf{p}_i$$

### 2. Khatib Obstacle Repulsion Force ($\mathbf{v}_{\text{obs}}$)
Using 360° 2D LiDAR range measurements $r(\theta)$ within trigger threshold $d_{\text{obs}}$:
$$\mathbf{v}_{\text{obs}} = \sum_{r < d_{\text{obs}}} \left( \frac{1}{r} - \frac{1}{d_{\text{obs}}} \right) \frac{1}{r^2} \begin{bmatrix} -\cos(\theta_i + \theta) \\ -\sin(\theta_i + \theta) \end{bmatrix}$$

### 3. Total Control Potential Vector
$$\mathbf{v}_{\text{total}} = w_s \mathbf{v}_{\text{sep}} + w_a \mathbf{v}_{\text{alg}} + w_c \mathbf{v}_{\text{coh}} + w_g \mathbf{v}_{\text{goal}} + w_o \mathbf{v}_{\text{obs}}$$

---

## 📂 Repository Structure

```
swarmg_ws/
├── docs/
│   └── images/
│       ├── gazebo_line_formation.png        # Gazebo line formation capture
│       ├── gazebo_triangle_formation.png    # Gazebo triangle formation capture
│       ├── gazebo_obstacle_avoidance.png    # Gazebo reactive obstacle avoidance capture
│       └── rviz_telemetry_visualizations.png # RViz dynamic 3D telemetry capture
├── src/
│   └── swarm_control/
│       ├── launch/
│       │   └── swarm_simulation.launch.py   # Spawns Gazebo world, 4 TB3 robots, static TFs
│       ├── resource/
│       │   └── swarm_control
│       ├── rviz/
│       │   └── swarm_view.rviz              # Telemetry & 3D marker configuration
│       ├── swarm_control/
│       │   ├── __init__.py
│       │   ├── swarm_controller_node        # Executable binary entrypoint wrapper
│       │   └── swarm_controller_node.py     # 20Hz Synchronous swarm optimization controller
│       ├── test/
│       │   └── test_swarm_behaviors.py      # Automated behavior & trajectory test suite
│       ├── worlds/
│       │   └── swarm_obstacle.world         # Gazebo simulation testing arena
│       ├── package.xml
│       └── setup.py
├── .gitignore
├── LICENSE
├── README.md
└── swarmg commands                          # Step-by-step terminal cheat-sheet
```

---

## 🚀 Installation & Setup

### Prerequisites
- **OS**: Ubuntu 22.04 LTS
- **ROS 2**: Humble Hawksbill
- **Gazebo**: Gazebo 11 (`gazebo_ros_pkgs`)
- **TurtleBot3 Packages**:
  ```bash
  sudo apt update
  sudo apt install -y ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-msgs ros-humble-tf2-ros
  ```

### Build the Workspace
```bash
cd ~/swarmg_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select swarm_control
source install/setup.bash
```

---

## 🎮 Execution Guide

Open **4 separate terminals** and run:

### **Terminal 1: Launch Gazebo Simulation Arena**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch swarm_control swarm_simulation.launch.py
```

### **Terminal 2: Launch Swarm Controller Node**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
ros2 run swarm_control swarm_controller_node
```

### **Terminal 3: Launch RViz2 Telemetry Viewer**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
rviz2 -d src/swarm_control/rviz/swarm_view.rviz
```

### 🕹️ **Terminal 4: Interactive Mission Commands & Formations**

#### **Task 1: Dynamic Formation Morphing**

- **Triangle (Vee) Formation (Mode 3)**:
  ```bash
  ros2 service call /mode_triangle std_srvs/srv/Empty {}
  ```
- **Line Formation (Mode 2)**:
  ```bash
  ros2 service call /mode_line std_srvs/srv/Empty {}
  ```
- **Square Formation (Mode 4)**:
  ```bash
  ros2 service call /mode_square std_srvs/srv/Empty {}
  ```
- **Circle Formation (Mode 5)**:
  ```bash
  ros2 service call /mode_circle std_srvs/srv/Empty {}
  ```
- **Free Flocking Mode (Mode 1)**:
  ```bash
  ros2 service call /mode_flocking std_srvs/srv/Empty {}
  ```

#### **Task 2: Obstacle-Aware Navigation & Goal Tracking**

- **Enable Obstacle-Aware Navigation (Mode 7)**:
  ```bash
  ros2 service call /mode_obstacle_goal std_srvs/srv/Empty {}
  ```
- **Publish a Navigation Goal**:
  ```bash
  ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'}, pose: {position: {x: 5.0, y: 4.0, z: 0.0}, orientation: {w: 1.0}}}"
  ```

---

## 🧪 Automated Testing

Run the comprehensive unit & trajectory behavior tests (11 automated tests):
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
python3 src/swarm_control/test/test_swarm_behaviors.py -v
```

---

## 📊 Services and Topics Summary

| Topic / Service | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/{rid}/odom` | `nav_msgs/msg/Odometry` | Sub | Real-time position & heading for each robot |
| `/{rid}/scan` | `sensor_msgs/msg/LaserScan` | Sub | 360° LiDAR range data for APF obstacle avoidance |
| `/{rid}/cmd_vel` | `geometry_msgs/msg/Twist` | Pub | Kinematic velocity commands per robot |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Sub | Swarm target coordinate destination |
| `/swarm_visualizations` | `visualization_msgs/msg/MarkerArray` | Pub | RViz markers for centroid, slots, slots-links, IDs, heading arrows |
| `/mode_line` | `std_srvs/srv/Empty` | Srv | Trigger Line formation |
| `/mode_triangle` | `std_srvs/srv/Empty` | Srv | Trigger Triangle formation |
| `/mode_square` | `std_srvs/srv/Empty` | Srv | Trigger Square formation |
| `/mode_circle` | `std_srvs/srv/Empty` | Srv | Trigger Circle formation |
| `/mode_flocking` | `std_srvs/srv/Empty` | Srv | Trigger Reynolds flocking |
| `/mode_obstacle_goal` | `std_srvs/srv/Empty` | Srv | Trigger obstacle-aware APF goal navigation |

---

## 📜 License
This project is licensed under the Apache-2.0 License - see the [LICENSE](LICENSE) file for details.
